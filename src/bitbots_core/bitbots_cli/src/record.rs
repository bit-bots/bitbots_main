//! MCAP recording and playback.
//!
//! Recordings use the `protobuf` message encoding with one `FileDescriptorSet` schema per type, which
//! Foxglove, Lichtblick and the `mcap` CLI read natively. Visualization types (tf, images, point clouds,
//! scene updates, grids, logs) are Foxglove schemas, so the 3D, image and log panels work out of the box.
//!
//! The log time of a message is the reception time in the recorder's clock (simulation time with
//! `--use-sim-time`), the publish time is the header stamp if the message has one.

#![allow(clippy::disallowed_methods)] // Playback timing and file splitting use wall time by design

use std::{
    collections::{BTreeMap, HashMap},
    fs::File,
    io::BufWriter,
    path::{Path, PathBuf},
    time::Duration,
};

use anyhow::{Context as _, Result, bail};
use bitbots_core::{Node, Qos, Time, pubsub::RawSample};
use regex::Regex;

use bitbots_core::dynamic;

/// Topics that are latched when played back
const LATCHED_TOPICS: &[&str] = &["/tf_static", "/robot_description", "/field/map"];

#[derive(Debug, Clone, clap::Args)]
pub struct RecordArgs {
    /// Topics to record (exact names). Records all topics if empty.
    pub topics: Vec<String>,
    /// Output file (default: recording_<date>.mcap; for a directory, existing or ending with `/`, that file in it).
    /// With splitting, `_<n>` is appended.
    #[arg(short, long)]
    pub output: Option<PathBuf>,
    /// Only record topics matching this regex
    #[arg(short = 'e', long)]
    pub regex: Option<String>,
    /// Do not record topics matching this regex
    #[arg(short = 'x', long)]
    pub exclude: Option<String>,
    /// Start a new file after this many MB
    #[arg(long)]
    pub split_size_mb: Option<u64>,
    /// Compression (zstd, lz4, none)
    #[arg(long, default_value = "zstd")]
    pub compression: String,
    /// Node name given by `bb launch` (the recorder runs as a tool and does not use it)
    #[arg(long, hide = true)]
    pub name: Option<String>,
}

struct FileWriter {
    writer: mcap::Writer<BufWriter<File>>,
    channels: HashMap<String, u16>,
    schemas: HashMap<String, u16>,
    sequence: HashMap<u16, u32>,
    bytes: u64,
}

impl FileWriter {
    fn create(path: &Path, compression: Option<mcap::Compression>) -> Result<Self> {
        let file = File::create(path).with_context(|| format!("Cannot create {}", path.display()))?;
        let writer = mcap::WriteOptions::new()
            .compression(compression)
            .profile("")
            .library(format!("bitbots_cli {}", env!("CARGO_PKG_VERSION")))
            .create(BufWriter::with_capacity(1 << 20, file))?;
        Ok(Self { writer, channels: HashMap::new(), schemas: HashMap::new(), sequence: HashMap::new(), bytes: 0 })
    }

    fn channel(&mut self, topic: &str, type_name: &str) -> Result<u16> {
        if let Some(id) = self.channels.get(topic) {
            return Ok(*id);
        }
        let schema_id = match self.schemas.get(type_name) {
            Some(id) => *id,
            None => {
                let id = self.writer.add_schema(type_name, "protobuf", &dynamic::schema_data(type_name)?)?;
                self.schemas.insert(type_name.to_string(), id);
                id
            }
        };
        let mut metadata = BTreeMap::new();
        if LATCHED_TOPICS.contains(&topic) {
            metadata.insert("latched".to_string(), "true".to_string());
        }
        let id = self.writer.add_channel(schema_id, topic, "protobuf", &metadata)?;
        self.channels.insert(topic.to_string(), id);
        Ok(id)
    }

    fn write(&mut self, sample: &RawSample, type_name: &str) -> Result<()> {
        let channel_id = self.channel(&sample.topic, type_name)?;
        let seq = self.sequence.entry(channel_id).or_default();
        *seq += 1;
        let log_time = sample.recv_time.as_nanos().max(0) as u64;
        let publish_time = sample.meta.and_then(|m| m.stamp_ns).map_or(log_time, |s| s.max(0) as u64);
        let data = sample.bytes();
        self.writer.write_to_known_channel(
            &mcap::records::MessageHeader { channel_id, sequence: *seq, log_time, publish_time },
            &data,
        )?;
        self.bytes += data.len() as u64;
        Ok(())
    }

    fn finish(mut self) -> Result<()> {
        self.writer.finish()?;
        Ok(())
    }
}

fn output_path(base: &Path, index: usize, split: bool) -> PathBuf {
    if !split {
        return base.to_path_buf();
    }
    let stem = base.file_stem().and_then(|s| s.to_str()).unwrap_or("recording");
    base.with_file_name(format!("{stem}_{index}.mcap"))
}

pub async fn record(node: Node, args: RecordArgs) -> Result<()> {
    let include = args.regex.as_deref().map(Regex::new).transpose()?;
    let exclude = args.exclude.as_deref().map(Regex::new).transpose()?;
    let wanted: Vec<String> = args.topics.iter().map(|t| node.resolve(t)).collect::<Result<_>>()?;
    let compression = match args.compression.as_str() {
        "zstd" => Some(mcap::Compression::Zstd),
        "lz4" => Some(mcap::Compression::Lz4),
        "none" => None,
        other => bail!("Unknown compression {other}"),
    };
    let default_name = || {
        PathBuf::from(format!(
            "recording_{}.mcap",
            Time::from_nanos(node.clock().now().as_nanos()).as_nanos() / 1_000_000_000
        ))
    };
    let base = match &args.output {
        // A directory (existing or ending with a slash): a recording with the default name in it
        Some(dir) if dir.is_dir() || dir.as_os_str().to_string_lossy().ends_with('/') => {
            std::fs::create_dir_all(dir).with_context(|| format!("Cannot create {}", dir.display()))?;
            dir.join(default_name())
        }
        Some(file) => file.clone(),
        None => default_name(),
    };
    let split = args.split_size_mb.is_some();
    let split_bytes = args.split_size_mb.unwrap_or(u64::MAX).saturating_mul(1 << 20);

    // Subscribe to everything (latched to also get the cached samples of latched publishers)
    let sub = node.raw_subscriber("/**", None, Qos::latched().depth(100_000)).await?;

    // Writing happens on a blocking thread so the subscriber never waits for disk IO
    let (tx, rx) = std::sync::mpsc::sync_channel::<(RawSample, String)>(100_000);
    let base2 = base.clone();
    let writer_thread = std::thread::spawn(move || -> Result<(u64, usize)> {
        let mut index = 0;
        let mut file = FileWriter::create(&output_path(&base2, index, split), compression)?;
        let mut total = 0u64;
        let mut count = 0usize;
        let mut warned = std::collections::HashSet::new();
        while let Ok((sample, type_name)) = rx.recv() {
            if let Err(e) = file.write(&sample, &type_name) {
                if warned.insert(sample.topic.clone()) {
                    eprintln!("Cannot record {} ({type_name}): {e}", sample.topic);
                }
                continue;
            }
            count += 1;
            if file.bytes >= split_bytes {
                total += file.bytes;
                file.finish()?;
                index += 1;
                file = FileWriter::create(&output_path(&base2, index, split), compression)?;
            }
        }
        total += file.bytes;
        file.finish()?;
        Ok((total, count))
    });

    eprintln!("Recording to {} (Ctrl+C to stop)", base.display());
    let mut last_status = std::time::Instant::now();
    let mut counts: BTreeMap<String, u64> = BTreeMap::new();
    let selected = |topic: &str| -> bool {
        (wanted.is_empty() || wanted.iter().any(|w| w == topic))
            && include.as_ref().is_none_or(|r| r.is_match(topic))
            && exclude.as_ref().is_none_or(|r| !r.is_match(topic))
    };
    loop {
        tokio::select! {
            sample = sub.recv() => {
                if !selected(&sample.topic) {
                    continue;
                }
                let Some(type_name) = sample.type_name.clone() else { continue };
                *counts.entry(sample.topic.clone()).or_default() += 1;
                if tx.try_send((sample, type_name)).is_err() {
                    eprintln!("Recorder can not keep up, dropping samples");
                }
            }
            () = bitbots_core::rt::shutdown_signal() => break,
        }
        if last_status.elapsed() > Duration::from_secs(5) {
            last_status = std::time::Instant::now();
            let total: u64 = counts.values().sum();
            eprintln!("Recorded {total} messages on {} topics", counts.len());
        }
    }
    drop(tx);
    let (bytes, count) = writer_thread.join().map_err(|_| anyhow::anyhow!("writer thread panicked"))??;
    eprintln!("Wrote {count} messages ({:.1} MB) to {}", bytes as f64 / 1e6, base.display());
    Ok(())
}

#[derive(Debug, Clone, clap::Args)]
pub struct PlayArgs {
    /// MCAP file
    pub file: PathBuf,
    /// Playback speed factor
    #[arg(short, long, default_value_t = 1.0)]
    pub rate: f64,
    /// Publish /clock from the recording (for nodes running with --use-sim-time)
    #[arg(long)]
    pub clock: bool,
    /// Loop the recording
    #[arg(short = 'l', long = "loop")]
    pub looping: bool,
    /// Skip the first seconds
    #[arg(long, default_value_t = 0.0)]
    pub start: f64,
    /// Only play topics matching this regex
    #[arg(short = 'e', long)]
    pub regex: Option<String>,
    /// Do not play topics matching this regex
    #[arg(short = 'x', long)]
    pub exclude: Option<String>,
    /// Remap a topic `from:=to`
    #[arg(long = "remap")]
    pub remaps: Vec<String>,
}

pub async fn play(node: Node, args: PlayArgs) -> Result<()> {
    let file = File::open(&args.file).with_context(|| format!("Cannot open {}", args.file.display()))?;
    let mapped = unsafe { memmap2::Mmap::map(&file)? };
    let include = args.regex.as_deref().map(Regex::new).transpose()?;
    let exclude = args.exclude.as_deref().map(Regex::new).transpose()?;
    let remaps: HashMap<String, String> =
        args.remaps.iter().filter_map(|r| r.split_once(":=")).map(|(a, b)| (a.to_string(), b.to_string())).collect();
    let mut publishers: HashMap<String, bitbots_core::pubsub::RawPublisher> = HashMap::new();
    let ctx = node.context().clone();
    loop {
        let mut first: Option<(u64, std::time::Instant)> = None;
        let start_offset = (args.start * 1e9) as u64;
        let mut last_clock = 0u64;
        for message in mcap::MessageStream::new(&mapped)? {
            let message = message?;
            let topic = message.channel.topic.as_str();
            if include.as_ref().is_some_and(|r| !r.is_match(topic))
                || exclude.as_ref().is_some_and(|r| r.is_match(topic))
            {
                continue;
            }
            if message.channel.message_encoding != "protobuf" {
                continue;
            }
            let Some(schema) = &message.channel.schema else { continue };
            let (t0, wall0) = *first.get_or_insert((message.log_time + start_offset, std::time::Instant::now()));
            if message.log_time < t0 {
                continue;
            }
            // Keep the original timing
            let target = Duration::from_secs_f64((message.log_time - t0) as f64 * 1e-9 / args.rate);
            if let Some(wait) = target.checked_sub(wall0.elapsed())
                && !wait.is_zero()
            {
                tokio::select! {
                    () = tokio::time::sleep(wait) => {}
                    () = bitbots_core::rt::shutdown_signal() => return Ok(()),
                }
            }
            if args.clock && message.log_time > last_clock + 1_000_000 {
                last_clock = message.log_time;
                ctx.publish_clock(Time::from_nanos(message.log_time as i64))?;
            }
            let out_topic = remaps.get(topic).cloned().unwrap_or_else(|| topic.to_string());
            if !publishers.contains_key(&out_topic) {
                let latched = message.channel.metadata.get("latched").is_some_and(|v| v == "true");
                let qos = if latched { Qos::latched() } else { Qos::default() };
                let publisher = node.raw_publisher(&out_topic, &schema.name, qos).await?;
                publishers.insert(out_topic.clone(), publisher);
            }
            let stamp = (message.publish_time != message.log_time).then_some(message.publish_time as i64);
            publishers[&out_topic].publish_bytes(message.data.to_vec(), stamp)?;
        }
        if !args.looping {
            break;
        }
    }
    // Give latched publishers a chance to serve late subscribers
    tokio::time::sleep(Duration::from_millis(200)).await;
    Ok(())
}

/// Summary of a recording
pub fn info(path: &Path) -> Result<()> {
    let file = File::open(path).with_context(|| format!("Cannot open {}", path.display()))?;
    let mapped = unsafe { memmap2::Mmap::map(&file)? };
    let mut topics: BTreeMap<String, (String, u64, u64, u64)> = BTreeMap::new();
    let (mut start, mut end) = (u64::MAX, 0u64);
    for message in mcap::MessageStream::new(&mapped)? {
        let message = message?;
        start = start.min(message.log_time);
        end = end.max(message.log_time);
        let schema = message.channel.schema.as_ref().map(|s| s.name.clone()).unwrap_or_default();
        let entry = topics.entry(message.channel.topic.clone()).or_insert((schema, 0, 0, 0));
        entry.1 += 1;
        entry.2 += message.data.len() as u64;
        entry.3 = message.log_time;
    }
    let duration = if end > start { (end - start) as f64 * 1e-9 } else { 0.0 };
    println!("File:     {}", path.display());
    println!("Duration: {duration:.2} s   Start: {:.3}   End: {:.3}", start as f64 * 1e-9, end as f64 * 1e-9);
    println!("{:<45} {:<40} {:>9} {:>9} {:>10}", "Topic", "Type", "Count", "Hz", "MB");
    for (topic, (ty, count, bytes, _)) in topics {
        let hz = if duration > 0.0 { count as f64 / duration } else { 0.0 };
        println!("{topic:<45} {ty:<40} {count:>9} {hz:>9.1} {:>10.2}", bytes as f64 / 1e6);
    }
    Ok(())
}
