//! Generates the type stubs of the native extension module with pyo3-stub-gen.
//! Run through `pixi run msgs`.

fn main() -> pyo3_stub_gen::Result<()> {
    _native::stub_info()?.generate()?;
    Ok(())
}
