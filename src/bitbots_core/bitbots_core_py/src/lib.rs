//! Native extension module `bitbots_core._native`.

use pyo3::prelude::*;

#[pymodule]
fn _native(m: &Bound<'_, PyModule>) -> PyResult<()> {
    let msgs = PyModule::new(m.py(), "msgs")?;
    bitbots_msgs::py::register(&msgs)?;
    m.add_submodule(&msgs)?;
    Ok(())
}
