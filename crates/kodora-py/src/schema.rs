//! Message schemas seen from Python, and conversion between Python objects
//! and Kodora values.

use std::sync::Arc;

use kodora_core::{Field, FieldType, Schema, Value};
use pyo3::prelude::*;
use pyo3::types::{PyBool, PyByteArray, PyBytes, PyList, PyString, PyTuple};

use crate::errors::kodora_error;

/// The type of one field, with the Python class of nested messages (needed
/// to rebuild Python objects when decoding).
enum PyFieldType {
    Primitive(FieldType),
    List(Box<PyFieldType>),
    Message(Py<PySchema>),
}

/// A message schema, created by the `@kodora.msg` decorator.
#[pyclass(name = "Schema", module = "kodora._core", frozen)]
pub struct PySchema {
    pub schema: Arc<Schema>,
    /// The Python class (a dataclass) of this message.
    class: Py<PyAny>,
    fields: Vec<(String, PyFieldType)>,
}

#[pymethods]
impl PySchema {
    /// `Schema(name, fields, cls)`.
    ///
    /// `fields` is a list of `(field_name, type)`, where `type` is one of
    /// `"bool"`, `"i8"`…`"u64"`, `"int"`, `"f32"`, `"float"`, `"str"`,
    /// `"bytes"`, `("list", type)` or another `Schema`.
    #[new]
    fn new(
        py: Python<'_>,
        name: &str,
        fields: Vec<(String, Bound<'_, PyAny>)>,
        cls: Py<PyAny>,
    ) -> PyResult<Self> {
        let mut core_fields = Vec::with_capacity(fields.len());
        let mut py_fields = Vec::with_capacity(fields.len());
        for (field_name, spec) in fields {
            let (core_type, py_type) = parse_spec(&spec)?;
            core_fields.push(Field::new(field_name.clone(), core_type));
            py_fields.push((field_name, py_type));
        }
        let schema = Schema::new(name, core_fields)
            .map_err(|err| kodora_error(py, err.code(), err.to_string()))?;
        Ok(Self {
            schema: Arc::new(schema),
            class: cls,
            fields: py_fields,
        })
    }

    #[getter]
    fn name(&self) -> &str {
        self.schema.name()
    }

    /// Human-readable description, for example `Chatter(text: str, count: int)`.
    #[getter]
    fn signature(&self) -> String {
        self.schema.signature()
    }

    /// Stable identifier of the message type.
    #[getter]
    fn fingerprint(&self) -> u64 {
        self.schema.fingerprint()
    }

    /// Encodes a message object into bytes (CDR). Mostly useful for tests.
    fn encode<'py>(
        &self,
        py: Python<'py>,
        obj: &Bound<'py, PyAny>,
    ) -> PyResult<Bound<'py, PyBytes>> {
        let value = self.to_value(obj)?;
        let bytes = kodora_core::encode(&self.schema, &value)
            .map_err(|err| kodora_error(py, err.code(), err.to_string()))?;
        Ok(PyBytes::new(py, &bytes))
    }

    /// Decodes bytes produced by `encode` back into a message object.
    fn decode(&self, py: Python<'_>, data: &[u8]) -> PyResult<Py<PyAny>> {
        let value = kodora_core::decode(&self.schema, data)
            .map_err(|err| kodora_error(py, err.code(), err.to_string()))?;
        self.to_object(py, &value)
    }

    fn __repr__(&self) -> String {
        format!("<kodora schema {}>", self.schema.signature())
    }
}

fn parse_spec(spec: &Bound<'_, PyAny>) -> PyResult<(FieldType, PyFieldType)> {
    if let Ok(schema) = spec.cast::<PySchema>() {
        let core = FieldType::Message(schema.get().schema.clone());
        return Ok((core, PyFieldType::Message(schema.clone().unbind())));
    }
    if let Ok(name) = spec.extract::<String>() {
        let ty = match name.as_str() {
            "bool" => FieldType::Bool,
            "i8" => FieldType::I8,
            "i16" => FieldType::I16,
            "i32" => FieldType::I32,
            "i64" | "int" => FieldType::I64,
            "u8" => FieldType::U8,
            "u16" => FieldType::U16,
            "u32" => FieldType::U32,
            "u64" => FieldType::U64,
            "f32" => FieldType::F32,
            "f64" | "float" => FieldType::F64,
            "str" => FieldType::String,
            "bytes" => FieldType::Bytes,
            other => {
                return Err(pyo3::exceptions::PyValueError::new_err(format!(
                    "unknown field type `{other}`"
                )));
            }
        };
        return Ok((ty.clone(), PyFieldType::Primitive(ty)));
    }
    if let Ok((kind, item)) = spec.extract::<(String, Bound<'_, PyAny>)>()
        && kind == "list"
    {
        let (core, py_type) = parse_spec(&item)?;
        return Ok((
            FieldType::List(Box::new(core)),
            PyFieldType::List(Box::new(py_type)),
        ));
    }
    Err(pyo3::exceptions::PyValueError::new_err(format!(
        "invalid field type specification: {spec}"
    )))
}

impl PySchema {
    /// Converts a Python message object into a Kodora value.
    pub fn to_value(&self, obj: &Bound<'_, PyAny>) -> PyResult<Value> {
        self.message_to_value(obj, "")
    }

    fn message_to_value(&self, obj: &Bound<'_, PyAny>, path: &str) -> PyResult<Value> {
        let py = obj.py();
        let class = self.class.bind(py);
        if !obj.is_instance(class)? {
            let what = if path.is_empty() {
                "a message".to_owned()
            } else {
                format!("field `{path}`")
            };
            return Err(kodora_error(
                py,
                "KD0201",
                format!(
                    "{what}: expected a `{}` message, got {}",
                    self.schema.name(),
                    type_name(obj)
                ),
            ));
        }
        let mut values = Vec::with_capacity(self.fields.len());
        for (name, ty) in &self.fields {
            let field_path = join(path, name);
            let field = obj.getattr(name.as_str())?;
            values.push(field_to_value(&self.schema, ty, &field, &field_path)?);
        }
        Ok(Value::Message(values))
    }

    /// Converts a Kodora value back into a Python message object.
    pub fn to_object(&self, py: Python<'_>, value: &Value) -> PyResult<Py<PyAny>> {
        let Value::Message(values) = value else {
            return Err(pyo3::exceptions::PyValueError::new_err(
                "expected a message value",
            ));
        };
        let mut args = Vec::with_capacity(values.len());
        for ((_, ty), value) in self.fields.iter().zip(values) {
            args.push(value_to_py(py, ty, value)?);
        }
        let args = PyTuple::new(py, args)?;
        Ok(self.class.bind(py).call1(args)?.unbind())
    }
}

fn field_to_value(
    schema: &Schema,
    ty: &PyFieldType,
    obj: &Bound<'_, PyAny>,
    path: &str,
) -> PyResult<Value> {
    let py = obj.py();
    let wrong = |expected: &str| {
        kodora_error(
            py,
            "KD0201",
            format!(
                "field `{path}` of `{}`: expected {expected}, got {} ({})",
                schema.name(),
                type_name(obj),
                short_repr(obj)
            ),
        )
    };
    match ty {
        PyFieldType::Message(nested) => nested.get().message_to_value(obj, path),
        PyFieldType::List(item) => {
            let items: Vec<Bound<'_, PyAny>> = if let Ok(list) = obj.cast::<PyList>() {
                list.iter().collect()
            } else if let Ok(tuple) = obj.cast::<PyTuple>() {
                tuple.iter().collect()
            } else {
                return Err(wrong("a list"));
            };
            let mut values = Vec::with_capacity(items.len());
            for (i, item_obj) in items.iter().enumerate() {
                values.push(field_to_value(
                    schema,
                    item,
                    item_obj,
                    &format!("{path}[{i}]"),
                )?);
            }
            Ok(Value::List(values))
        }
        PyFieldType::Primitive(prim) => {
            let expected = prim.to_string();
            match prim {
                FieldType::Bool => obj
                    .cast::<PyBool>()
                    .map(|b| Value::Bool(b.is_true()))
                    .map_err(|_| wrong("bool (True or False)")),
                FieldType::String => obj
                    .cast::<PyString>()
                    .map_err(|_| wrong("str"))
                    .and_then(|s| Ok(Value::String(s.to_str()?.to_owned()))),
                FieldType::Bytes => {
                    if let Ok(bytes) = obj.cast::<PyBytes>() {
                        Ok(Value::Bytes(bytes.as_bytes().to_vec()))
                    } else if let Ok(bytes) = obj.cast::<PyByteArray>() {
                        Ok(Value::Bytes(bytes.to_vec()))
                    } else {
                        Err(wrong("bytes"))
                    }
                }
                FieldType::F32 | FieldType::F64 => {
                    if obj.is_instance_of::<PyBool>() || obj.is_instance_of::<PyString>() {
                        return Err(wrong(&expected));
                    }
                    let v: f64 = obj.extract().map_err(|_| wrong(&expected))?;
                    Ok(if matches!(prim, FieldType::F32) {
                        Value::F32(v as f32)
                    } else {
                        Value::F64(v)
                    })
                }
                _ => int_to_value(prim, obj).map_err(|out_of_range| {
                    if out_of_range {
                        kodora_error(
                            py,
                            "KD0201",
                            format!(
                                "field `{path}` of `{}`: {} does not fit in {expected}",
                                schema.name(),
                                short_repr(obj)
                            ),
                        )
                    } else {
                        wrong(&expected)
                    }
                }),
            }
        }
    }
}

/// Converts a Python int into an integer value. On failure, returns `true`
/// if the value is an int that is out of range, `false` if it is not an int.
fn int_to_value(ty: &FieldType, obj: &Bound<'_, PyAny>) -> Result<Value, bool> {
    // Only real ints: no floats, no bools, no strings.
    if !obj.is_instance_of::<pyo3::types::PyInt>() || obj.is_instance_of::<PyBool>() {
        return Err(false);
    }
    let value = match ty {
        FieldType::I8 => obj.extract().map(Value::I8),
        FieldType::I16 => obj.extract().map(Value::I16),
        FieldType::I32 => obj.extract().map(Value::I32),
        FieldType::I64 => obj.extract().map(Value::I64),
        FieldType::U8 => obj.extract().map(Value::U8),
        FieldType::U16 => obj.extract().map(Value::U16),
        FieldType::U32 => obj.extract().map(Value::U32),
        FieldType::U64 => obj.extract().map(Value::U64),
        _ => return Err(false),
    };
    value.map_err(|_| true)
}

fn value_to_py(py: Python<'_>, ty: &PyFieldType, value: &Value) -> PyResult<Py<PyAny>> {
    Ok(match (ty, value) {
        (PyFieldType::Message(nested), value) => nested.get().to_object(py, value)?,
        (PyFieldType::List(item), Value::List(items)) => {
            let objs = items
                .iter()
                .map(|v| value_to_py(py, item, v))
                .collect::<PyResult<Vec<_>>>()?;
            PyList::new(py, objs)?.into_any().unbind()
        }
        (_, Value::Bool(v)) => PyBool::new(py, *v).to_owned().into_any().unbind(),
        (_, Value::I8(v)) => v.into_pyobject(py)?.into_any().unbind(),
        (_, Value::I16(v)) => v.into_pyobject(py)?.into_any().unbind(),
        (_, Value::I32(v)) => v.into_pyobject(py)?.into_any().unbind(),
        (_, Value::I64(v)) => v.into_pyobject(py)?.into_any().unbind(),
        (_, Value::U8(v)) => v.into_pyobject(py)?.into_any().unbind(),
        (_, Value::U16(v)) => v.into_pyobject(py)?.into_any().unbind(),
        (_, Value::U32(v)) => v.into_pyobject(py)?.into_any().unbind(),
        (_, Value::U64(v)) => v.into_pyobject(py)?.into_any().unbind(),
        (_, Value::F32(v)) => f64::from(*v).into_pyobject(py)?.into_any().unbind(),
        (_, Value::F64(v)) => v.into_pyobject(py)?.into_any().unbind(),
        (_, Value::String(v)) => PyString::new(py, v).into_any().unbind(),
        (_, Value::Bytes(v)) => PyBytes::new(py, v).into_any().unbind(),
        _ => {
            return Err(pyo3::exceptions::PyValueError::new_err(
                "value does not match its schema",
            ));
        }
    })
}

fn type_name(obj: &Bound<'_, PyAny>) -> String {
    obj.get_type()
        .name()
        .map(|name| name.to_string())
        .unwrap_or_else(|_| "?".into())
}

/// `repr()` of a value, cut to stay readable in an error message.
fn short_repr(obj: &Bound<'_, PyAny>) -> String {
    let repr = obj
        .repr()
        .map(|r| r.to_string())
        .unwrap_or_else(|_| "?".into());
    if repr.chars().count() > 40 {
        format!("{}…", repr.chars().take(40).collect::<String>())
    } else {
        repr
    }
}

fn join(path: &str, name: &str) -> String {
    if path.is_empty() {
        name.to_owned()
    } else {
        format!("{path}.{name}")
    }
}
