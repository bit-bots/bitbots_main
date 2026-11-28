//! Native extension module `bitbots_core._native`: message classes and the runtime bindings.
//! The typed public API is the Python package `bitbots_core` built on top of it.

use pyo3::prelude::*;

mod runtime;

#[pymodule]
fn _native(m: &Bound<'_, PyModule>) -> PyResult<()> {
    let msgs = PyModule::new(m.py(), "msgs")?;
    bitbots_msgs::py::register(&msgs)?;
    m.add_submodule(&msgs)?;
    runtime::register(m)?;
    Ok(())
}

pyo3_stub_gen::define_stub_info_gatherer!(stub_info);
