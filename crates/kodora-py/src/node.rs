//! Nodes, publishers and the router, seen from Python.

use std::collections::HashMap;
use std::sync::Mutex;
use std::time::Duration;

use kodora_core::{Inbox, Node, Publisher, Responder, Router, Service, Subscriber};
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

/// What `PyNode::recv` returns: `(id, message, error, responder)`.
type Delivery = (
    u64,
    Option<Py<PyAny>>,
    Option<Py<PyAny>>,
    Option<Py<PyResponder>>,
);

/// A service with its request and response types.
type Offered = (Service, Py<PySchema>, Py<PySchema>);

/// The low-level node. The user-facing `kodora.Node` wraps it.
#[pyclass(name = "Node", module = "kodora._core", frozen)]
pub struct PyNode {
    node: Node,
    inbox: Inbox,
    subscribers: Mutex<HashMap<u64, (Subscriber, Py<PySchema>)>>,
    services: Mutex<HashMap<u64, Offered>>,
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
            services: Mutex::new(HashMap::new()),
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

    /// Uses the topic `to` wherever the node's code says `topic` (`topics:`
    /// in robot.yaml).
    fn rename_topic(&self, py: Python<'_>, topic: &str, to: &str) -> PyResult<()> {
        self.node
            .rename_topic(topic, to)
            .map_err(|err| core_error(py, &err))
    }

    /// Whether the robot was asked to stop (`kd run` stops or restarts it):
    /// `spin()` then returns.
    fn shutdown_requested(&self) -> bool {
        self.node.shutdown_requested()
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

    /// Declares the parameter `name` with `default` (JSON text); returns its
    /// value (JSON text): the one from `robot.yaml` if there is one.
    fn declare_param(&self, py: Python<'_>, name: &str, default: &str) -> PyResult<String> {
        let default = parse_json(name, default)?;
        let value = self
            .node
            .declare_param(name, default)
            .map_err(|err| core_error(py, &err))?;
        Ok(value.to_string())
    }

    /// The value of the parameter `name`, as JSON text.
    fn param(&self, py: Python<'_>, name: &str) -> PyResult<String> {
        let value = self.node.param(name).map_err(|err| core_error(py, &err))?;
        Ok(value.to_string())
    }

    /// Changes the parameter `name` to `value` (JSON text); returns the value
    /// stored (an integer given for a number becomes a number).
    fn set_param(&self, py: Python<'_>, name: &str, value: &str) -> PyResult<String> {
        let value = parse_json(name, value)?;
        let stored = self
            .node
            .set_param(name, value)
            .map_err(|err| core_error(py, &err))?;
        Ok(stored.to_string())
    }

    /// The names of the parameters, sorted.
    fn param_names(&self) -> Vec<String> {
        self.node.params().into_keys().collect()
    }

    /// The parameters changed by tools since the last call:
    /// `[(name, value as JSON text)]`.
    fn param_changes(&self) -> Vec<(String, String)> {
        self.node
            .param_changes()
            .into_iter()
            .map(|(name, value)| (name, value.to_string()))
            .collect()
    }

    /// Offers the service `name`; returns the id used by `recv`.
    fn serve(
        &self,
        py: Python<'_>,
        name: &str,
        request: Py<PySchema>,
        response: Py<PySchema>,
    ) -> PyResult<u64> {
        let service = self
            .node
            .service(
                name,
                request.get().schema.clone(),
                response.get().schema.clone(),
                &self.inbox,
            )
            .map_err(|err| core_error(py, &err))?;
        let id = service.id();
        self.lock_services()
            .insert(id, (service, request, response));
        Ok(id)
    }

    /// Calls the service `name` with `message` (a `request` message) and
    /// returns its answer (a `response` message), waiting up to `timeout`
    /// seconds.
    fn call(
        &self,
        py: Python<'_>,
        name: &str,
        request: Py<PySchema>,
        message: &Bound<'_, PyAny>,
        response: Py<PySchema>,
        timeout: f64,
    ) -> PyResult<Py<PyAny>> {
        let timeout = Duration::try_from_secs_f64(timeout.max(0.0)).unwrap_or(Duration::ZERO);
        let value = request.get().to_value(message)?;
        let request = request.get().schema.clone();
        let response_schema = response.get().schema.clone();
        // Wait for the answer without holding the GIL.
        let answer = py
            .detach(|| {
                let answer = self.node.call(name, &request, &value, timeout)?;
                answer.decode_as(&response_schema)
            })
            .map_err(|err| core_error(py, &err))?;
        response.get().to_object(py, &answer)
    }

    /// Waits up to `timeout` seconds for the next message or service
    /// request.
    ///
    /// Returns `None` on timeout, else `(id, message, error, responder)`
    /// where exactly one of `message` and `error` is not `None`, and
    /// `responder` answers a service request (it is `None` for a message).
    fn recv(&self, py: Python<'_>, timeout: f64) -> PyResult<Option<Delivery>> {
        let timeout = Duration::try_from_secs_f64(timeout.max(0.0)).unwrap_or(Duration::ZERO);
        // Wait without holding the GIL so other Python threads keep running.
        let Some(received) = py.detach(|| self.inbox.recv_timeout(timeout)) else {
            return Ok(None);
        };
        let id = received.subscriber;
        let error = |err: &kodora_core::Error| core_error(py, err).into_value(py).into_any();
        if let Some(responder) = received.reply {
            let (request, response) = match self.lock_services().get(&id) {
                Some((_, request, response)) => (request.clone_ref(py), response.clone_ref(py)),
                // Withdrawn while the request was in flight: dropping the
                // responder tells the caller.
                None => return Ok(None),
            };
            let responder = Py::new(
                py,
                PyResponder {
                    responder: Mutex::new(Some(responder)),
                    schema: response,
                },
            )?;
            return match received.result {
                Err(err) => Ok(Some((id, None, Some(error(&err)), Some(responder)))),
                Ok(value) => {
                    let message = request.get().to_object(py, &value)?;
                    Ok(Some((id, Some(message), None, Some(responder))))
                }
            };
        }
        match received.result {
            Err(err) => Ok(Some((id, None, Some(error(&err)), None))),
            Ok(value) => {
                let schema = match self.lock_subscribers().get(&id) {
                    Some((_, schema)) => schema.clone_ref(py),
                    // Unsubscribed while the message was in flight.
                    None => return Ok(None),
                };
                let message = schema.get().to_object(py, &value)?;
                Ok(Some((id, Some(message), None, None)))
            }
        }
    }
}

/// Reads a parameter value written in JSON by the Python side.
fn parse_json(name: &str, text: &str) -> PyResult<serde_json::Value> {
    serde_json::from_str(text).map_err(|_| {
        pyo3::exceptions::PyValueError::new_err(format!(
            "parameter `{name}`: use a number, text, True or False, or a list or dict of them"
        ))
    })
}

impl PyNode {
    fn lock_services(&self) -> std::sync::MutexGuard<'_, HashMap<u64, Offered>> {
        self.services
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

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

/// Answers one service request. Answering twice does nothing.
#[pyclass(name = "Responder", module = "kodora._core", frozen)]
pub struct PyResponder {
    // `None` once answered. The mutex lets a shared (`frozen`) Python
    // object give the responder away when answering.
    responder: Mutex<Option<Responder>>,
    schema: Py<PySchema>,
}

#[pymethods]
impl PyResponder {
    /// The name of the service called (for example `/sim/reset`).
    #[getter]
    fn service(&self) -> String {
        self.lock()
            .as_ref()
            .map(|responder| responder.service().to_owned())
            .unwrap_or_default()
    }

    /// Sends `message` back to the caller. If it is not a message of the
    /// response type, the caller is told that the service failed, and the
    /// error is raised.
    fn reply(&self, py: Python<'_>, message: &Bound<'_, PyAny>) -> PyResult<()> {
        let Some(responder) = self.lock().take() else {
            return Ok(());
        };
        match self.schema.get().to_value(message) {
            Ok(value) => py
                .detach(|| responder.reply(&value))
                .map_err(|err| core_error(py, &err)),
            Err(err) => {
                let reason = err
                    .value(py)
                    .str()
                    .map(|text| text.to_string())
                    .unwrap_or_default();
                responder.fail(&format!("it answered a wrong message: {reason}"));
                Err(err)
            }
        }
    }

    /// Tells the caller that the service failed, and why.
    fn fail(&self, py: Python<'_>, message: &str) {
        if let Some(responder) = self.lock().take() {
            py.detach(|| responder.fail(message));
        }
    }
}

impl PyResponder {
    fn lock(&self) -> std::sync::MutexGuard<'_, Option<Responder>> {
        self.responder
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }
}
