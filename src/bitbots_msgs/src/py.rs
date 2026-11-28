//! Python bindings of the generated message types (feature `python`).
//!
//! Every message is exposed as a Python class that wraps the Rust (prost) struct. Python code
//! can construct messages with keyword arguments (`Pose(position=Point(x=1.0))`), derive modified
//! copies (`msg.replace(x=2.0)`) and mutate them in place like ROS messages
//! (`msg.pose.position.x = 1.0`).
//!
//! In-place mutation of nested fields works through *write-through views*: reading a nested message or
//! repeated field returns a view that references the root message and the path to the field. All reads
//! and writes go directly into the Rust struct, so nothing is silently written to a temporary copy.
//! Serialization always happens in Rust with prost.
//!
//! Views reference a field path, not an object identity: after `p = msg.pose; msg.pose = Pose()`,
//! `p` refers to the new pose. A view of a list element whose index was removed raises `IndexError`.

use std::{
    any::Any,
    collections::HashMap,
    sync::{Arc, OnceLock},
};

use parking_lot::Mutex;

use pyo3::{
    buffer::PyBuffer,
    exceptions::{PyIndexError, PyTypeError},
    prelude::*,
    pyclass::PyClass,
    types::{PyBytes, PyDict, PyList, PySlice, PyTuple, PyType},
};

/// Type erased root storage shared by a message object and all views into it
type Root = Arc<Mutex<Box<dyn Any + Send>>>;
/// Navigates from the root storage to the referenced value
type Accessor<T> = Arc<dyn for<'a> Fn(&'a mut (dyn Any + Send)) -> Option<&'a mut T> + Send + Sync>;

fn make_accessor<T, F>(f: F) -> Accessor<T>
where
    F: for<'a> Fn(&'a mut (dyn Any + Send)) -> Option<&'a mut T> + Send + Sync + 'static,
{
    Arc::new(f)
}

fn downcast_root<T: 'static>(root: &mut (dyn Any + Send)) -> Option<&mut T> {
    root.downcast_mut::<T>()
}

/// Reference to a value that lives inside a (possibly larger) message
pub struct MsgRef<T> {
    root: Root,
    accessor: Accessor<T>,
}

impl<T> Clone for MsgRef<T> {
    fn clone(&self) -> Self {
        Self { root: self.root.clone(), accessor: self.accessor.clone() }
    }
}

impl<T: Send + 'static> MsgRef<T> {
    /// Creates a new root holding `value`
    pub fn owned(value: T) -> Self {
        Self { root: Arc::new(Mutex::new(Box::new(value))), accessor: make_accessor(downcast_root::<T>) }
    }

    /// Runs `f` with mutable access to the referenced value
    #[inline]
    pub fn with<R>(&self, f: impl FnOnce(&mut T) -> R) -> PyResult<R> {
        let mut guard = self.root.lock();
        match (self.accessor)(&mut **guard) {
            Some(value) => Ok(f(value)),
            None => Err(PyIndexError::new_err("The message element referenced by this view no longer exists")),
        }
    }

    /// Clones the referenced value
    pub fn get(&self) -> PyResult<T>
    where
        T: Clone,
    {
        self.with(|v| v.clone())
    }

    /// Creates a view of a part of the referenced value
    pub fn child<C, F>(&self, f: F) -> MsgRef<C>
    where
        C: Send + 'static,
        F: for<'a> Fn(&'a mut T) -> Option<&'a mut C> + Send + Sync + 'static,
    {
        let parent = self.accessor.clone();
        MsgRef { root: self.root.clone(), accessor: make_accessor(move |root| parent(root).and_then(|p| f(p))) }
    }
}

/// Per-object cache of child views (nested messages and lists). Views are path based, so a cached view stays
/// valid when the field is reassigned; caching makes repeated access cheap and keeps `msg.a is msg.a`.
pub struct ViewCache(Box<[pyo3::sync::PyOnceLock<Py<PyAny>>]>);

impl ViewCache {
    pub fn new(n: usize) -> Self {
        Self((0..n).map(|_| pyo3::sync::PyOnceLock::new()).collect())
    }

    #[inline]
    pub fn get(
        &self,
        py: Python<'_>,
        slot: usize,
        create: impl FnOnce() -> PyResult<Py<PyAny>>,
    ) -> PyResult<Py<PyAny>> {
        let cell = &self.0[slot];
        cell.get_or_try_init(py, create).map(|v| v.clone_ref(py))
    }
}

/// Implemented by all generated messages that have a Python class
pub trait PyMsg: crate::Msg + PartialEq {
    type Class: PyClass<Frozen = pyo3::pyclass::boolean_struct::True> + Sync;

    fn wrap(r: MsgRef<Self>) -> Self::Class;
    fn inner(class: &Self::Class) -> &MsgRef<Self>;
    fn py_repr(&self) -> String;
}

/// Creates a Python object for a (view of a) message
pub fn wrap_msg<T: PyMsg>(py: Python<'_>, r: MsgRef<T>) -> PyResult<Py<PyAny>>
where
    T::Class: Into<pyo3::PyClassInitializer<T::Class>>,
{
    Ok(Py::new(py, T::wrap(r))?.into_any())
}

/// Extracts (a copy of) a message of type `T` from a Python object
pub fn extract_msg<T: PyMsg>(obj: &Bound<'_, PyAny>) -> PyResult<T> {
    match obj.cast::<T::Class>() {
        Ok(class) => T::inner(class.get()).get(),
        Err(_) => Err(PyTypeError::new_err(format!(
            "Expected a {} message, got {}",
            T::TYPE_NAME,
            obj.get_type().name().map(|n| n.to_string()).unwrap_or_default()
        ))),
    }
}

/// Conversion of scalar field values between Rust and Python
pub trait PyScalar: Clone + PartialEq + Send + Sync + 'static {
    fn to_py(&self, py: Python<'_>) -> PyResult<Py<PyAny>>;
    fn from_py(obj: &Bound<'_, PyAny>) -> PyResult<Self>;
    fn repr(&self) -> String;
}

macro_rules! py_scalar {
    ($($t:ty),*) => {$(
        impl PyScalar for $t {
            #[inline]
            fn to_py(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
                Ok(self.into_pyobject(py)?.to_owned().into_any().unbind())
            }
            #[inline]
            fn from_py(obj: &Bound<'_, PyAny>) -> PyResult<Self> {
                obj.extract()
            }
            fn repr(&self) -> String {
                format!("{self:?}")
            }
        }
    )*};
}
py_scalar!(i32, i64, u32, u64, f32, f64);

impl PyScalar for bool {
    fn to_py(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(pyo3::types::PyBool::new(py, *self).to_owned().into_any().unbind())
    }
    fn from_py(obj: &Bound<'_, PyAny>) -> PyResult<Self> {
        // Accept anything truthy like ROS messages (e.g. numpy booleans)
        obj.is_truthy()
    }
    fn repr(&self) -> String {
        if *self { "True".into() } else { "False".into() }
    }
}

impl PyScalar for String {
    fn to_py(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(self.into_pyobject(py)?.into_any().unbind())
    }
    fn from_py(obj: &Bound<'_, PyAny>) -> PyResult<Self> {
        obj.extract()
    }
    fn repr(&self) -> String {
        format!("{self:?}")
    }
}

impl PyScalar for prost::bytes::Bytes {
    fn to_py(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(PyBytes::new(py, self).into_any().unbind())
    }
    fn from_py(obj: &Bound<'_, PyAny>) -> PyResult<Self> {
        if let Ok(b) = obj.cast::<PyBytes>() {
            return Ok(prost::bytes::Bytes::copy_from_slice(b.as_bytes()));
        }
        // bytearray, memoryview, numpy arrays, ...
        let buffer = PyBuffer::<u8>::get(obj)?;
        Ok(prost::bytes::Bytes::from(buffer.to_vec(obj.py())?))
    }
    fn repr(&self) -> String {
        format!("<{} bytes>", self.len())
    }
}

impl<T: PyScalar> PyScalar for Option<T> {
    fn to_py(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        match self {
            Some(v) => v.to_py(py),
            None => Ok(py.None()),
        }
    }
    fn from_py(obj: &Bound<'_, PyAny>) -> PyResult<Self> {
        if obj.is_none() { Ok(None) } else { T::from_py(obj).map(Some) }
    }
    fn repr(&self) -> String {
        match self {
            Some(v) => v.repr(),
            None => "None".into(),
        }
    }
}

pub fn repr_list<T>(items: &[T], f: impl Fn(&T) -> String) -> String {
    let parts: Vec<String> = items.iter().map(f).collect();
    format!("[{}]", parts.join(", "))
}

// ------------------------------------------------------------------------------------------ repeated fields

/// Operations of a repeated field view, implemented for scalar and message elements
trait ListOps: Send + Sync {
    fn len(&self) -> PyResult<usize>;
    fn get(&self, py: Python<'_>, index: usize) -> PyResult<Py<PyAny>>;
    fn set(&self, index: usize, value: &Bound<'_, PyAny>) -> PyResult<()>;
    fn insert(&self, index: usize, value: &Bound<'_, PyAny>) -> PyResult<()>;
    fn remove(&self, index: usize) -> PyResult<()>;
    fn replace_range(&self, start: usize, end: usize, values: &Bound<'_, PyAny>) -> PyResult<()>;
    fn repr(&self) -> PyResult<String>;
}

struct ScalarList<E: PyScalar> {
    vec: MsgRef<Vec<E>>,
}

pub fn extract_all<E>(values: &Bound<'_, PyAny>, f: impl Fn(&Bound<'_, PyAny>) -> PyResult<E>) -> PyResult<Vec<E>> {
    let mut out = Vec::with_capacity(values.len().unwrap_or(0));
    for item in values.try_iter()? {
        out.push(f(&item?)?);
    }
    Ok(out)
}

impl<E: PyScalar> ListOps for ScalarList<E> {
    fn len(&self) -> PyResult<usize> {
        self.vec.with(|v| v.len())
    }
    fn get(&self, py: Python<'_>, index: usize) -> PyResult<Py<PyAny>> {
        self.vec.with(|v| v.get(index).cloned())?.ok_or_else(|| PyIndexError::new_err("index out of range"))?.to_py(py)
    }
    fn set(&self, index: usize, value: &Bound<'_, PyAny>) -> PyResult<()> {
        let value = E::from_py(value)?;
        self.vec
            .with(|v| v.get_mut(index).map(|slot| *slot = value))?
            .ok_or_else(|| PyIndexError::new_err("index out of range"))
    }
    fn insert(&self, index: usize, value: &Bound<'_, PyAny>) -> PyResult<()> {
        let value = E::from_py(value)?;
        self.vec.with(|v| v.insert(index.min(v.len()), value))
    }
    fn remove(&self, index: usize) -> PyResult<()> {
        self.vec
            .with(|v| (index < v.len()).then(|| v.remove(index)).map(|_| ()))?
            .ok_or_else(|| PyIndexError::new_err("index out of range"))
    }
    fn replace_range(&self, start: usize, end: usize, values: &Bound<'_, PyAny>) -> PyResult<()> {
        let values = extract_all(values, E::from_py)?;
        self.vec.with(|v| {
            let end = end.min(v.len());
            let start = start.min(end);
            v.splice(start..end, values);
        })
    }
    fn repr(&self) -> PyResult<String> {
        self.vec.with(|v| repr_list(v, PyScalar::repr))
    }
}

struct MessageList<E: PyMsg> {
    vec: MsgRef<Vec<E>>,
    /// Views of the elements by index (index based like the views themselves)
    elements: Mutex<Vec<Option<Py<PyAny>>>>,
}

impl<E: PyMsg> ListOps for MessageList<E>
where
    E::Class: Into<pyo3::PyClassInitializer<E::Class>>,
{
    fn len(&self) -> PyResult<usize> {
        self.vec.with(|v| v.len())
    }
    fn get(&self, py: Python<'_>, index: usize) -> PyResult<Py<PyAny>> {
        if index >= self.len()? {
            return Err(PyIndexError::new_err("index out of range"));
        }
        if let Some(Some(view)) = self.elements.lock().get(index) {
            return Ok(view.clone_ref(py));
        }
        let view = wrap_msg(py, self.vec.child(move |v: &mut Vec<E>| v.get_mut(index)))?;
        let mut cache = self.elements.lock();
        if cache.len() <= index {
            cache.resize_with(index + 1, || None);
        }
        cache[index] = Some(view.clone_ref(py));
        Ok(view)
    }
    fn set(&self, index: usize, value: &Bound<'_, PyAny>) -> PyResult<()> {
        let value = extract_msg::<E>(value)?;
        self.vec
            .with(|v| v.get_mut(index).map(|slot| *slot = value))?
            .ok_or_else(|| PyIndexError::new_err("index out of range"))
    }
    fn insert(&self, index: usize, value: &Bound<'_, PyAny>) -> PyResult<()> {
        let value = extract_msg::<E>(value)?;
        self.vec.with(|v| v.insert(index.min(v.len()), value))
    }
    fn remove(&self, index: usize) -> PyResult<()> {
        self.vec
            .with(|v| (index < v.len()).then(|| v.remove(index)).map(|_| ()))?
            .ok_or_else(|| PyIndexError::new_err("index out of range"))
    }
    fn replace_range(&self, start: usize, end: usize, values: &Bound<'_, PyAny>) -> PyResult<()> {
        let values = extract_all(values, extract_msg::<E>)?;
        self.vec.with(|v| {
            let end = end.min(v.len());
            let start = start.min(end);
            v.splice(start..end, values);
        })
    }
    fn repr(&self) -> PyResult<String> {
        self.vec.with(|v| repr_list(v, PyMsg::py_repr))
    }
}

/// A write-through view of a repeated message field. Behaves like a Python list.
#[pyclass(module = "bitbots_core.msgs", name = "RepeatedField", frozen, sequence)]
pub struct RepeatedField {
    ops: Box<dyn ListOps>,
}

impl RepeatedField {
    pub fn scalars<E: PyScalar>(vec: MsgRef<Vec<E>>) -> Self {
        Self { ops: Box::new(ScalarList { vec }) }
    }

    pub fn messages<E: PyMsg>(vec: MsgRef<Vec<E>>) -> Self
    where
        E::Class: Into<pyo3::PyClassInitializer<E::Class>>,
    {
        Self { ops: Box::new(MessageList { vec, elements: Mutex::new(Vec::new()) }) }
    }

    fn normalize(&self, index: isize) -> PyResult<usize> {
        let len = self.ops.len()? as isize;
        let i = if index < 0 { index + len } else { index };
        if i < 0 || i >= len { Err(PyIndexError::new_err("index out of range")) } else { Ok(i as usize) }
    }

    fn items(&self, py: Python<'_>) -> PyResult<Vec<Py<PyAny>>> {
        (0..self.ops.len()?).map(|i| self.ops.get(py, i)).collect()
    }
}

#[pymethods]
impl RepeatedField {
    fn __len__(&self) -> PyResult<usize> {
        self.ops.len()
    }

    fn __getitem__(&self, py: Python<'_>, index: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        if let Ok(slice) = index.cast::<PySlice>() {
            let ind = slice.indices(self.ops.len()? as isize)?;
            let mut out = Vec::with_capacity(ind.slicelength);
            let mut i = ind.start;
            for _ in 0..ind.slicelength {
                out.push(self.ops.get(py, i as usize)?);
                i += ind.step;
            }
            return Ok(PyList::new(py, out)?.into_any().unbind());
        }
        let i = self.normalize(index.extract()?)?;
        self.ops.get(py, i)
    }

    fn __setitem__(&self, index: &Bound<'_, PyAny>, value: &Bound<'_, PyAny>) -> PyResult<()> {
        if let Ok(slice) = index.cast::<PySlice>() {
            let ind = slice.indices(self.ops.len()? as isize)?;
            if ind.step != 1 {
                return Err(PyTypeError::new_err("Extended slice assignment is not supported"));
            }
            return self.ops.replace_range(ind.start as usize, (ind.start + ind.slicelength as isize) as usize, value);
        }
        let i = self.normalize(index.extract()?)?;
        self.ops.set(i, value)
    }

    fn __delitem__(&self, index: isize) -> PyResult<()> {
        let i = self.normalize(index)?;
        self.ops.remove(i)
    }

    fn __iter__(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(PyList::new(py, self.items(py)?)?.try_iter()?.into_any().unbind())
    }

    fn __eq__(&self, py: Python<'_>, other: &Bound<'_, PyAny>) -> PyResult<bool> {
        let Ok(other_len) = other.len() else { return Ok(false) };
        if other_len != self.ops.len()? {
            return Ok(false);
        }
        for (i, item) in other.try_iter()?.enumerate() {
            if !self.ops.get(py, i)?.bind(py).eq(item?)? {
                return Ok(false);
            }
        }
        Ok(true)
    }

    fn __repr__(&self) -> PyResult<String> {
        self.ops.repr()
    }

    fn append(&self, value: &Bound<'_, PyAny>) -> PyResult<()> {
        self.ops.insert(usize::MAX, value)
    }

    fn extend(&self, values: &Bound<'_, PyAny>) -> PyResult<()> {
        let len = self.ops.len()?;
        self.ops.replace_range(len, len, values)
    }

    fn insert(&self, index: isize, value: &Bound<'_, PyAny>) -> PyResult<()> {
        let len = self.ops.len()? as isize;
        let i = if index < 0 { (index + len).max(0) } else { index.min(len) };
        self.ops.insert(i as usize, value)
    }

    #[pyo3(signature = (index = -1))]
    fn pop(&self, py: Python<'_>, index: isize) -> PyResult<Py<PyAny>> {
        let i = self.normalize(index)?;
        // Materialize the element before removing it, as message elements are views
        let item = self.ops.get(py, i)?;
        let item = match item.bind(py).call_method0("copy") {
            Ok(copy) => copy.unbind(),
            Err(_) => item,
        };
        self.ops.remove(i)?;
        Ok(item)
    }

    fn clear(&self, py: Python<'_>) -> PyResult<()> {
        let len = self.ops.len()?;
        self.ops.replace_range(0, len, PyTuple::empty(py).as_any())
    }

    /// Index of the first element equal to `value` (like `list.index`)
    #[pyo3(signature = (value, start = 0, stop = None))]
    fn index(&self, py: Python<'_>, value: &Bound<'_, PyAny>, start: isize, stop: Option<isize>) -> PyResult<usize> {
        let len = self.ops.len()? as isize;
        let clamp = |i: isize| if i < 0 { (i + len).max(0) } else { i.min(len) } as usize;
        let (start, stop) = (clamp(start), clamp(stop.unwrap_or(len)));
        for i in start..stop {
            if self.ops.get(py, i)?.bind(py).eq(value)? {
                return Ok(i);
            }
        }
        Err(pyo3::exceptions::PyValueError::new_err("value is not in the list"))
    }

    /// Number of elements equal to `value`
    fn count(&self, py: Python<'_>, value: &Bound<'_, PyAny>) -> PyResult<usize> {
        let mut n = 0;
        for i in 0..self.ops.len()? {
            if self.ops.get(py, i)?.bind(py).eq(value)? {
                n += 1;
            }
        }
        Ok(n)
    }

    fn __contains__(&self, py: Python<'_>, value: &Bound<'_, PyAny>) -> PyResult<bool> {
        Ok(self.count(py, value)? > 0)
    }

    fn __reversed__(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let mut items = self.items(py)?;
        items.reverse();
        Ok(PyList::new(py, items)?.try_iter()?.into_any().unbind())
    }

    /// Concatenation returns a plain list
    fn __add__(&self, py: Python<'_>, other: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        let list = PyList::new(py, self.items(py)?)?;
        for item in other.try_iter()? {
            list.append(item?)?;
        }
        Ok(list.into_any().unbind())
    }

    fn __radd__(&self, py: Python<'_>, other: &Bound<'_, PyAny>) -> PyResult<Py<PyAny>> {
        let list = PyList::empty(py);
        for item in other.try_iter()? {
            list.append(item?)?;
        }
        for item in self.items(py)? {
            list.append(item)?;
        }
        Ok(list.into_any().unbind())
    }

    /// Returns the elements as a plain Python list
    fn to_list(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        Ok(PyList::new(py, self.items(py)?)?.into_any().unbind())
    }
}

// ------------------------------------------------------------------------------------------ codecs

/// Encodes a message object of type `T` (no copy of the Rust struct)
pub fn encode_msg<T: PyMsg>(obj: &Bound<'_, PyAny>) -> PyResult<(&'static str, Vec<u8>, Option<i64>)> {
    let class =
        obj.cast::<T::Class>().map_err(|_| PyTypeError::new_err(format!("Expected a {} message", T::TYPE_NAME)))?;
    T::inner(class.get()).with(|m| (T::TYPE_NAME, m.encode_to_vec(), m.stamp_ns()))
}

/// Decodes bytes into a new Python object of message type `T`
pub fn decode_msg<T: PyMsg>(py: Python<'_>, data: &[u8]) -> PyResult<Py<PyAny>>
where
    T::Class: Into<pyo3::PyClassInitializer<T::Class>>,
{
    let msg = T::decode(data)
        .map_err(|e| pyo3::exceptions::PyValueError::new_err(format!("Invalid {}: {e}", T::TYPE_NAME)))?;
    wrap_msg(py, MsgRef::owned(msg))
}

/// Decodes a message from any Python object supporting the buffer protocol
pub fn decode_bytes<T: crate::Msg>(data: &Bound<'_, PyAny>) -> PyResult<T> {
    let result = if let Ok(b) = data.cast::<PyBytes>() {
        T::decode(b.as_bytes())
    } else {
        T::decode(PyBuffer::<u8>::get(data)?.to_vec(data.py())?.as_slice())
    };
    result.map_err(|e| pyo3::exceptions::PyValueError::new_err(format!("Invalid {}: {e}", T::TYPE_NAME)))
}

/// Creates a Python `IntEnum` (used for nested protobuf enums)
pub fn make_int_enum(py: Python<'_>, name: &str, values: &[(&str, i32)]) -> PyResult<Py<PyAny>> {
    let members = PyList::new(py, values.iter().map(|(n, v)| (*n, *v)))?;
    Ok(py.import("enum")?.getattr("IntEnum")?.call1((name, members))?.unbind())
}

// ------------------------------------------------------------------------------------------ registry

/// Encodes a Python message object: returns the type name, the encoded bytes and the stamp
pub type EncodeFn = fn(&Bound<'_, PyAny>) -> PyResult<(&'static str, Vec<u8>, Option<i64>)>;
/// Decodes bytes into a Python message object
pub type DecodeFn = fn(Python<'_>, &[u8]) -> PyResult<Py<PyAny>>;

pub struct Codec {
    pub type_name: &'static str,
    pub encode: EncodeFn,
    pub decode: DecodeFn,
}

struct Registry {
    by_type_ptr: HashMap<usize, &'static Codec>,
    by_name: HashMap<&'static str, (&'static Codec, Py<PyType>)>,
}

static REGISTRY: OnceLock<Registry> = OnceLock::new();

/// Encodes any generated message object (fast lookup by its Python type)
pub fn encode_any(obj: &Bound<'_, PyAny>) -> PyResult<(&'static str, Vec<u8>, Option<i64>)> {
    let registry = REGISTRY.get().ok_or_else(|| PyTypeError::new_err("Message bindings are not registered"))?;
    let ptr = obj.get_type().as_ptr() as usize;
    match registry.by_type_ptr.get(&ptr) {
        Some(codec) => (codec.encode)(obj),
        None => Err(PyTypeError::new_err(format!(
            "{} is not a Bit-Bots message",
            obj.get_type().name().map(|n| n.to_string()).unwrap_or_default()
        ))),
    }
}

/// Decodes bytes of the given protobuf type into a Python message object
pub fn decode_any(py: Python<'_>, type_name: &str, data: &[u8]) -> PyResult<Py<PyAny>> {
    let registry = REGISTRY.get().ok_or_else(|| PyTypeError::new_err("Message bindings are not registered"))?;
    match registry.by_name.get(type_name) {
        Some((codec, _)) => (codec.decode)(py, data),
        None => Err(PyTypeError::new_err(format!("Unknown message type {type_name}"))),
    }
}

/// Looks up the Python class of a protobuf type name
pub fn type_object(py: Python<'_>, type_name: &str) -> Option<Py<PyType>> {
    REGISTRY.get()?.by_name.get(type_name).map(|(_, t)| t.clone_ref(py))
}

/// Type name of a Python message class (or instance)
pub fn type_name_of(obj: &Bound<'_, PyAny>) -> PyResult<String> {
    obj.getattr("TYPE_NAME")?.extract()
}

/// Python helper to restore pickled messages
#[pyfunction]
fn _load(py: Python<'_>, type_name: &str, data: &[u8]) -> PyResult<Py<PyAny>> {
    decode_any(py, type_name, data)
}

/// Looks up the class of a protobuf type name (e.g. `geometry_msgs.Pose`)
#[pyfunction]
fn get_type(py: Python<'_>, type_name: &str) -> PyResult<Py<PyType>> {
    type_object(py, type_name).ok_or_else(|| PyTypeError::new_err(format!("Unknown message type {type_name}")))
}

/// Registers all message classes in `parent` as submodules (one per protobuf package)
pub fn register(parent: &Bound<'_, PyModule>) -> PyResult<()> {
    let py = parent.py();
    parent.add_class::<RepeatedField>()?;
    parent.add_function(wrap_pyfunction!(_load, parent)?)?;
    parent.add_function(wrap_pyfunction!(get_type, parent)?)?;
    let mut by_type_ptr = HashMap::new();
    let mut by_name = HashMap::new();
    for (package, classes) in generated::modules(py)? {
        let module = PyModule::new(py, package)?;
        for (name, class, codec) in classes {
            if let Some(name) = name {
                module.add(name, class.bind(py))?;
            }
            if let Some(codec) = codec {
                by_type_ptr.insert(class.as_ptr() as usize, codec);
                by_name.insert(codec.type_name, (codec, class));
            }
        }
        parent.add_submodule(&module)?;
    }
    let _ = REGISTRY.set(Registry { by_type_ptr, by_name });
    Ok(())
}

/// Generated classes
#[allow(non_camel_case_types, non_snake_case, non_upper_case_globals, unused_mut, unused_variables, clippy::all)]
pub mod generated {
    use super::*;
    include!(concat!(env!("OUT_DIR"), "/_py.rs"));
}
