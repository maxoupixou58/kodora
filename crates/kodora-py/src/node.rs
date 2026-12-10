//! Nodes, publishers and the router, seen from Python.

use std::collections::HashMap;
use std::sync::Mutex;
use std::time::Duration;

use kodora_core::{Inbox, Node, Publisher, Router, Subscriber};
use pyo3::prelude::*;

use crate::errors::core_error;
use crate::schema::PySchema;

/// A local router. `kd run` starts one; tests can start their own.
#[pyclass(name = "Router", module = "kodora._core", frozen)]
pub struct PyRouter {
    router: Router,
}

#[pymethods]
impl PyRouter {
    /// Starts a router on `endpoint` (for example `"127.0.0.1:7447"`), or on
    /// a free local port when `endpoint` is `None`.
    #[new]
    #[pyo3(signature = (endpoint=None))]
    fn new(py: Python<'_>, endpoint: Option<&str>) -> PyResult<Self> {
        let router = py
            .detach(|| match endpoint {
                Some(endpoint) => Router::start(endpoint),
                None => Router::start_on_free_port(),
            })
            .map_err(|err| core_error(py, &err))?;
        Ok(Self { router })
    }

    #[getter]
    fn endpoint(&self) -> &str {
        self.router.endpoint()
    }
}

/// What `PyNode::recv` returns: `(subscription_id, message, error)`.
type Delivery = (u64, Option<Py<PyAny>>, Option<Py<PyAny>>);

/// The low-level node. The user-facing `kodora.Node` wraps it.
#[pyclass(name = "Node", module = "kodora._core", frozen)]
pub struct PyNode {
    node: Node,
    inbox: Inbox,
    subscribers: Mutex<HashMap<u64, (Subscriber, Py<PySchema>)>>,
}

#[pymethods]
impl PyNode {
    /// Connects a node named `name` to the router at `endpoint`.
    /// `program` says what runs it (for example `nodes/avoid.py`), for the
    /// tools.
    #[new]
    #[pyo3(signature = (name, endpoint, program=None))]
    fn new(py: Python<'_>, name: &str, endpoint: &str, program: Option<&str>) -> PyResult<Self> {
        // Connecting can take a few seconds: let other Python threads run.
        let node = py
            .detach(|| Node::connect(name, endpoint))
            .map_err(|err| core_error(py, &err))?;
        if let Some(program) = program {
            node.set_program(program);
        }
        Ok(Self {
            node,
            inbox: Inbox::new(),
            subscribers: Mutex::new(HashMap::new()),
        })
    }

    #[getter]
    fn name(&self) -> &str {
        self.node.name()
    }

    fn publisher(
        &self,
        py: Python<'_>,
        topic: &str,
        schema: Py<PySchema>,
    ) -> PyResult<PyPublisher> {
        let publisher = self
            .node
            .publisher(topic, schema.get().schema.clone())
            .map_err(|err| core_error(py, &err))?;
        Ok(PyPublisher { publisher, schema })
    }

    /// Subscribes to `topic`; returns the subscription id used by `recv`.
    fn subscribe(&self, py: Python<'_>, topic: &str, schema: Py<PySchema>) -> PyResult<u64> {
        let subscriber = self
            .node
            .subscriber(topic, schema.get().schema.clone(), &self.inbox)
            .map_err(|err| core_error(py, &err))?;
        let id = subscriber.id();
        self.lock_subscribers().insert(id, (subscriber, schema));
        Ok(id)
    }

    /// Waits up to `timeout` seconds for the next message on any topic.
    ///
    /// Returns `None` on timeout, else `(subscription_id, message, error)`
    /// where exactly one of `message` and `error` is not `None`.
    fn recv(&self, py: Python<'_>, timeout: f64) -> PyResult<Option<Delivery>> {
        let timeout = Duration::try_from_secs_f64(timeout.max(0.0)).unwrap_or(Duration::ZERO);
        // Wait without holding the GIL so other Python threads keep running.
        let Some(received) = py.detach(|| self.inbox.recv_timeout(timeout)) else {
            return Ok(None);
        };
        let id = received.subscriber;
        match received.result {
            Err(err) => Ok(Some((
                id,
                None,
                Some(core_error(py, &err).into_value(py).into_any()),
            ))),
            Ok(value) => {
                let schema = match self.lock_subscribers().get(&id) {
                    Some((_, schema)) => schema.clone_ref(py),
                    // Unsubscribed while the message was in flight.
                    None => return Ok(None),
                };
                let message = schema.get().to_object(py, &value)?;
                Ok(Some((id, Some(message), None)))
            }
        }
    }
}

impl PyNode {
    fn lock_subscribers(
        &self,
    ) -> std::sync::MutexGuard<'_, HashMap<u64, (Subscriber, Py<PySchema>)>> {
        self.subscribers
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }
}

/// Publishes messages of one type on one topic.
#[pyclass(name = "Publisher", module = "kodora._core", frozen)]
pub struct PyPublisher {
    publisher: Publisher,
    schema: Py<PySchema>,
}

#[pymethods]
impl PyPublisher {
    #[getter]
    fn topic(&self) -> &str {
        self.publisher.topic()
    }

    fn publish(&self, py: Python<'_>, message: &Bound<'_, PyAny>) -> PyResult<()> {
        let value = self.schema.get().to_value(message)?;
        py.detach(|| self.publisher.publish(&value))
            .map_err(|err| core_error(py, &err))
    }
}
