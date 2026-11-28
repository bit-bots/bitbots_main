//! Generic particle filter (port of `particle_filter::ParticleFilter` with importance resampling).
//!
//! The per-particle work (motion model and measurement) runs in parallel on the rayon pool.

use rand::Rng;
use rayon::prelude::*;

/// A state that can be estimated by the filter
pub trait State: Clone + Default + Send + Sync {
    /// `self * factor` (weighted sums for estimates)
    fn scaled(&self, factor: f64) -> Self;
    /// `self += other`
    fn accumulate(&mut self, other: &Self);
}

#[derive(Clone, Debug, Default)]
pub struct Particle<S> {
    pub state: S,
    /// Unnormalized weight
    weight: f64,
    normalization: f64,
    pub is_explorer: bool,
}

impl<S> Particle<S> {
    fn new(state: S, weight: f64) -> Self {
        Self { state, weight, normalization: 1.0, is_explorer: false }
    }

    /// Normalized weight
    #[inline]
    pub fn weight(&self) -> f64 {
        self.weight * self.normalization
    }
}

/// Moves particles according to the odometry and adds noise
pub trait MovementModel<S>: Sync {
    type Motion: Sync;
    fn drift<R: Rng>(&self, state: &mut S, motion: &Self::Motion, rng: &mut R);
    fn diffuse<R: Rng>(&self, state: &mut S, rng: &mut R);
}

/// Rates how well a particle explains the current measurements
pub trait ObservationModel<S>: Sync {
    fn measure(&self, state: &S) -> f64;
    fn measurements_available(&self) -> bool;
    fn min_weight(&self) -> f64;
    /// Whether new weights are added to the previous ones
    fn accumulate_weights(&self) -> bool {
        true
    }
}

/// Distribution to draw initial particle states from
pub trait StateDistribution<S>: Sync {
    fn draw<R: Rng>(&self, rng: &mut R) -> S;
}

/// Systematic importance resampling (optionally resetting the weights afterwards)
#[derive(Clone, Debug)]
pub struct ImportanceResampling {
    pub reset_weights: bool,
    pub particle_reset_weight: f64,
}

impl ImportanceResampling {
    pub fn resample<S: Clone, R: Rng>(&self, source: &[Particle<S>], destination: &mut [Particle<S>], rng: &mut R) {
        let inverse_num = 1.0 / source.len() as f64;
        let start = rng.random::<f64>() * inverse_num;
        let mut cumulative = source[0].weight();
        let mut source_index = 0;
        for (dest_index, dest) in destination.iter_mut().enumerate() {
            let prob_sum = start + inverse_num * dest_index as f64;
            while prob_sum > cumulative {
                source_index += 1;
                if source_index >= source.len() {
                    source_index = source.len() - 1;
                    break;
                }
                cumulative += source[source_index].weight();
            }
            *dest = source[source_index].clone();
            if self.reset_weights {
                dest.weight = self.particle_reset_weight;
            }
        }
    }
}

pub struct ParticleFilter<S> {
    current: Vec<Particle<S>>,
    last: Vec<Particle<S>>,
    pub resampling: ImportanceResampling,
}

impl<S: State> ParticleFilter<S> {
    pub fn new(num_particles: usize, resampling: ImportanceResampling) -> Self {
        assert!(num_particles > 0, "The particle filter needs at least one particle");
        let initial_weight = 1.0 / num_particles as f64;
        let particles = vec![Particle::new(S::default(), initial_weight); num_particles];
        Self { current: particles.clone(), last: particles, resampling }
    }

    pub fn len(&self) -> usize {
        self.current.len()
    }

    pub fn is_empty(&self) -> bool {
        self.current.is_empty()
    }

    pub fn particles(&self) -> &[Particle<S>] {
        &self.current
    }

    pub fn draw_all_from<D: StateDistribution<S>, R: Rng>(&mut self, distribution: &D, rng: &mut R) {
        for p in &mut self.current {
            p.state = distribution.draw(rng);
        }
    }

    /// Applies the motion (odometry) to all particles
    pub fn drift<M: MovementModel<S>>(&mut self, model: &M, motion: &M::Motion) {
        self.current.par_iter_mut().for_each_init(rand::rng, |rng, p| model.drift(&mut p.state, motion, rng));
    }

    /// Adds diffusion noise to all particles
    pub fn diffuse<M: MovementModel<S>>(&mut self, model: &M) {
        self.current.par_iter_mut().for_each_init(rand::rng, |rng, p| model.diffuse(&mut p.state, rng));
    }

    /// Weights all particles with the observation model (in parallel), normalizes and sorts them (best first)
    pub fn measure<O: ObservationModel<S>>(&mut self, model: &O) {
        let accumulate = model.accumulate_weights();
        let available = model.measurements_available();
        let min_weight = model.min_weight();
        self.current.par_iter_mut().for_each(|p| {
            let mut weight = if accumulate { p.weight } else { 0.0 };
            if p.is_explorer && !available {
                weight += min_weight;
            } else {
                weight += model.measure(&p.state);
            }
            p.weight = weight;
        });
        let sum: f64 = self.current.iter().map(|p| p.weight).sum();
        for p in &mut self.current {
            p.normalization = 1.0 / sum;
        }
        self.current.par_sort_by(|a, b| b.weight().total_cmp(&a.weight()));
    }

    pub fn resample<R: Rng>(&mut self, rng: &mut R) {
        std::mem::swap(&mut self.current, &mut self.last);
        self.resampling.resample(&self.last, &mut self.current, rng);
    }

    pub fn max_weight(&self) -> f64 {
        self.current[0].weight()
    }

    /// Weighted mean of the best `percentage` percent of the particles (at least the best one)
    pub fn best_x_percent_estimate(&self, percentage: f64) -> S {
        let mut estimate = self.current[0].state.scaled(self.current[0].weight());
        let mut weight_sum = self.current[0].weight();
        let num = self.num_to_consider(percentage);
        for p in self.current.iter().take(num).skip(1) {
            estimate.accumulate(&p.state.scaled(p.weight()));
            weight_sum += p.weight();
        }
        estimate.scaled(1.0 / weight_sum)
    }

    pub(crate) fn num_to_consider(&self, percentage: f64) -> usize {
        // Same float arithmetic as the original implementation
        (self.current.len() as f32 / 100.0 * percentage as f32) as usize
    }
}
