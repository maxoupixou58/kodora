//! Services: a node answers requests from other nodes.
//!
//! A service is named like a topic (`/sim/reset`). The node that offers it
//! declares a Zenoh *queryable* on `kd/@srv/<name>`; a call is a Zenoh *get*
//! on that key. Requests and answers are encoded in CDR and carry the same
//! metadata as published messages, so both sides check the types.
//!
//! Requests are delivered to the node's [`Inbox`], like messages, so a node
//! handles them one at a time with its other callbacks.

use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use zenoh::Wait;
use zenoh::query::{ConsolidationMode, Query, ReplyError};
use zenoh::sample::Sample;

use crate::codec::{self, Value};
use crate::error::{Error, Result};
use crate::graph::{NodeInfo, ServiceInfo, TypeInfo, describe_all};
use crate::meta::Metadata;
use crate::names::{did_you_mean, normalize_service, service_key};
use crate::node::{Delivery, Inbox, Listed, NEXT_SUBSCRIBER_ID, Node};
use crate::schema::Schema;
use crate::signature::parse_signature;

/// Zenoh gives up on a call a little after we do, so the timeout reported
/// is always ours.
const TIMEOUT_MARGIN: Duration = Duration::from_millis(500);

/// How often a call asks again for a service nobody offers yet.
const RETRY_PERIOD: Duration = Duration::from_millis(100);

/// How long a call to a service nobody offers may take to end after its
/// deadline. Shorter than [`TIMEOUT_MARGIN`]: a query still waiting for its
/// node's answer then is a timeout, not an unknown service.
const LAST_END: Duration = Duration::from_millis(250);

/// How long to look for close service names when a service is unknown.
const SUGGEST_TIMEOUT: Duration = Duration::from_millis(500);

/// A service offered by a node. Dropping it withdraws the service.
pub struct Service {
    id: u64,
    name: String,
    _queryable: zenoh::query::Queryable<()>,
    _listed: Listed,
}

impl Service {
    /// Identifier of this service, found in [`Received::subscriber`](crate::Received::subscriber).
    pub fn id(&self) -> u64 {
        self.id
    }

    /// The normalized service name (for example `/sim/reset`).
    pub fn name(&self) -> &str {
        &self.name
    }
}

/// What a service needs to check requests and send answers.
pub(crate) struct ServiceSide {
    name: String,
    key: String,
    node: String,
    request: Arc<Schema>,
    response: Arc<Schema>,
    response_metadata: Vec<u8>,
}

/// A request waiting in an inbox.
pub(crate) struct Incoming {
    payload: Vec<u8>,
    responder: Responder,
}

impl Incoming {
    /// Decodes the request; the responder answers it.
    pub(crate) fn open(self) -> (Result<Value>, Responder) {
        let request =
            codec::decode(&self.responder.side.request, &self.payload).map_err(Error::from);
        (request, self.responder)
    }
}

/// Answers one service request. Dropping it without answering tells the
/// caller that the service failed, so a caller never waits for nothing.
pub struct Responder {
    // `None` once answered.
    query: Option<Query>,
    side: Arc<ServiceSide>,
}

impl std::fmt::Debug for Responder {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Responder")
            .field("service", &self.side.name)
            .field("answered", &self.query.is_none())
            .finish()
    }
}

impl Responder {
    /// The normalized name of the service called.
    pub fn service(&self) -> &str {
        &self.side.name
    }

    /// The type of the answer expected by [`reply`](Self::reply).
    pub fn response_schema(&self) -> &Arc<Schema> {
        &self.side.response
    }

    /// Sends `value` (a [`Value::Message`] of the response type) back to
    /// the caller.
    ///
    /// If `value` does not match the response type, the caller is told that
    /// the service failed, and the error is returned.
    pub fn reply(mut self, value: &Value) -> Result<()> {
        let Some(query) = self.query.take() else {
            return Ok(());
        };
        match codec::encode(&self.side.response, value) {
            Ok(bytes) => {
                query
                    .reply(&self.side.key, bytes)
                    .attachment(self.side.response_metadata.clone())
                    .wait()?;
                Ok(())
            }
            Err(err) => {
                let err = Error::from(err);
                send_failure(&query, Failure::failed(&self.side, &err.to_string()));
                Err(err)
            }
        }
    }

    /// Tells the caller that the service failed, and why.
    pub fn fail(mut self, message: &str) {
        if let Some(query) = self.query.take() {
            send_failure(&query, Failure::failed(&self.side, message));
        }
    }
}

impl Drop for Responder {
    fn drop(&mut self) {
        if let Some(query) = self.query.take() {
            let failure = Failure::failed(&self.side, "it stopped without answering");
            send_failure(&query, failure);
        }
    }
}

/// Why a service could not answer, sent to the caller in JSON.
#[derive(Debug, Serialize, Deserialize)]
#[serde(tag = "code")]
enum Failure {
    /// The request does not have the type the service takes.
    #[serde(rename = "KD0903")]
    TypeMismatch {
        node: String,
        offered: String,
        used: String,
    },
    /// The service ran but failed.
    #[serde(rename = "KD0904")]
    Failed { node: String, message: String },
}

impl Failure {
    fn failed(side: &ServiceSide, message: &str) -> Self {
        Failure::Failed {
            node: side.node.clone(),
            message: message.to_owned(),
        }
    }

    fn into_error(self, service: &str) -> Error {
        match self {
            Failure::TypeMismatch {
                node,
                offered,
                used,
            } => Error::ServiceTypeMismatch {
                service: service.to_owned(),
                node,
                part: "request",
                offered,
                used,
            },
            Failure::Failed { node, message } => Error::ServiceFailed {
                service: service.to_owned(),
                node,
                message,
            },
        }
    }
}

fn send_failure(query: &Query, failure: Failure) {
    // Serializing plain strings cannot fail. If the caller already gave
    // up, there is nobody to tell: the error is ignored.
    let json = serde_json::to_vec(&failure).unwrap_or_default();
    let _ = query.reply_err(json).wait();
}

/// Reads the request of `query`, or says why it cannot be used.
fn request_payload(query: &Query, side: &ServiceSide) -> Result<Vec<u8>, Failure> {
    let metadata = query
        .attachment()
        .and_then(|bytes| Metadata::decode(&bytes.to_bytes()).ok());
    let offered = side.request.full_signature();
    match metadata {
        Some(metadata) if metadata.fingerprint == side.request.fingerprint() => Ok(query
            .payload()
            .map(|payload| payload.to_bytes().into_owned())
            .unwrap_or_default()),
        Some(metadata) => Err(Failure::TypeMismatch {
            node: side.node.clone(),
            offered,
            used: metadata.signature,
        }),
        None => Err(Failure::TypeMismatch {
            node: side.node.clone(),
            offered,
            used: "a request without Kodora metadata".to_owned(),
        }),
    }
}

/// The answer of a service, not decoded yet.
#[derive(Debug, Clone)]
pub struct Answer {
    /// Normalized service name.
    pub service: String,
    /// Name of the node that answered.
    pub node: String,
    /// Full signature of the answer's type.
    pub signature: String,
    /// Fingerprint of the answer's type.
    pub fingerprint: u64,
    /// The encoded answer.
    pub payload: Vec<u8>,
}

impl Answer {
    /// Decodes the answer with the type described by its signature.
    pub fn decode(&self) -> Result<(Arc<Schema>, Value)> {
        let schema = parse_signature(&self.signature)?;
        let value = codec::decode(&schema, &self.payload)?;
        Ok((schema, value))
    }

    /// Decodes the answer, which must be a `schema` message.
    pub fn decode_as(&self, schema: &Schema) -> Result<Value> {
        if self.fingerprint != schema.fingerprint() {
            return Err(Error::ServiceTypeMismatch {
                service: self.service.clone(),
                node: self.node.clone(),
                part: "response",
                offered: self.signature.clone(),
                used: schema.full_signature(),
            });
        }
        Ok(codec::decode(schema, &self.payload)?)
    }

    fn from_sample(service: &str, sample: &Sample) -> Result<Self> {
        let metadata = sample
            .attachment()
            .ok_or("it has no Kodora metadata")
            .and_then(|bytes| Metadata::decode(&bytes.to_bytes()))
            .map_err(|details| Error::BadMetadata {
                topic: service.to_owned(),
                details: details.into(),
            })?;
        Ok(Self {
            service: service.to_owned(),
            node: metadata.node,
            signature: metadata.signature,
            fingerprint: metadata.fingerprint,
            payload: sample.payload().to_bytes().into_owned(),
        })
    }
}

impl Node {
    /// Offers the service `name`: requests of type `request` are delivered
    /// to `inbox`, tagged with the returned service's id, and each must be
    /// answered with a `response` message through its [`Responder`].
    pub fn service(
        &self,
        name: &str,
        request: Arc<Schema>,
        response: Arc<Schema>,
        inbox: &Inbox,
    ) -> Result<Service> {
        let name = self.renamed(normalize_service(name)?);
        let id = NEXT_SUBSCRIBER_ID.fetch_add(1, Ordering::Relaxed);
        let info = ServiceInfo {
            name: name.clone(),
            request: TypeInfo::new(&request),
            response: TypeInfo::new(&response),
        };
        let side = Arc::new(ServiceSide {
            key: service_key(&name),
            name: name.clone(),
            node: self.name().to_owned(),
            response_metadata: Metadata {
                fingerprint: response.fingerprint(),
                node: self.name().to_owned(),
                signature: response.full_signature(),
            }
            .encode(),
            request,
            response,
        });
        let sender = inbox.sender.clone();
        let callback_side = Arc::clone(&side);
        let queryable = self
            .session()
            .declare_queryable(side.key.clone())
            .callback(move |query| match request_payload(&query, &callback_side) {
                Ok(payload) => {
                    let responder = Responder {
                        query: Some(query),
                        side: Arc::clone(&callback_side),
                    };
                    // If the inbox is gone (the node is stopping), the
                    // responder is dropped and the caller told so.
                    let _ = sender.send(Delivery::Request(id, Incoming { payload, responder }));
                }
                Err(failure) => send_failure(&query, failure),
            })
            .wait()?;
        let entry = self.presence().add_service(info);
        Ok(Service {
            id,
            name,
            _queryable: queryable,
            _listed: Listed {
                presence: Arc::clone(self.presence()),
                entry,
            },
        })
    }

    /// Calls the service `name` with `value` (a `request` message) and
    /// waits up to `timeout` for its answer.
    ///
    /// If no node offers the service yet, the call waits for one until
    /// `timeout`, so a node can call a service of a node started at the
    /// same time.
    ///
    /// Use [`Answer::decode_as`] to check and decode the answer.
    pub fn call(
        &self,
        name: &str,
        request: &Schema,
        value: &Value,
        timeout: Duration,
    ) -> Result<Answer> {
        let name = self.renamed(normalize_service(name)?);
        if self.presence().offers(&name) {
            return Err(Error::SelfCall {
                node: self.name().to_owned(),
                service: name,
            });
        }
        let payload = codec::encode(request, value)?;
        let metadata = Metadata {
            fingerprint: request.fingerprint(),
            node: self.name().to_owned(),
            signature: request.full_signature(),
        }
        .encode();
        let deadline = Instant::now() + timeout;
        loop {
            let replies = self
                .session()
                .get(service_key(&name))
                .payload(payload.clone())
                .attachment(metadata.clone())
                .consolidation(ConsolidationMode::None)
                .timeout(deadline.saturating_duration_since(Instant::now()) + TIMEOUT_MARGIN)
                .wait()?;
            let reply = match replies.recv_deadline(deadline) {
                // The deadline passed. On a busy computer, a call to a
                // service nobody offers may just not have ended yet: give
                // it a moment, so that it is reported as unknown, not as
                // too slow.
                Ok(None) => replies.recv_timeout(LAST_END),
                other => other,
            };
            match reply {
                Ok(Some(reply)) => {
                    return match reply.result() {
                        Ok(sample) => Answer::from_sample(&name, sample),
                        Err(error) => Err(failure_error(&name, error)),
                    };
                }
                Ok(None) => {
                    return Err(Error::ServiceTimeout {
                        service: name,
                        seconds: timeout.as_secs_f64(),
                    });
                }
                // The call ended without any answer: nobody offers the
                // service. Its node may be starting (`kd run` starts all
                // the nodes together): ask again until the deadline.
                Err(_) if Instant::now() + RETRY_PERIOD < deadline => {
                    std::thread::sleep(RETRY_PERIOD);
                }
                Err(_) => return Err(self.unknown_service(name)),
            }
        }
    }

    fn unknown_service(&self, name: String) -> Error {
        unknown_service(&name, &describe_all(self.session(), SUGGEST_TIMEOUT))
    }
}

/// The error for a call to `name`, which none of `nodes` offers, with a
/// close name when there is one.
pub fn unknown_service(name: &str, nodes: &[NodeInfo]) -> Error {
    let mut offered: Vec<(&str, &str)> = nodes
        .iter()
        .flat_map(|node| {
            node.services
                .iter()
                .map(|service| (service.name.as_str(), node.name.as_str()))
        })
        .collect();
    offered.sort();
    offered.dedup_by_key(|(service, _)| *service);
    let names = || offered.iter().map(|(service, _)| *service);
    let hint = if names().any(|service| service == name) {
        "Fix: the node that offers it is starting or stopping; try again.".to_owned()
    } else if let Some(close) = did_you_mean(name, names()) {
        let node = offered
            .iter()
            .find(|(service, _)| *service == close)
            .map_or("", |(_, node)| node);
        format!("Fix: did you mean `{close}`? (offered by `{node}`)")
    } else if offered.is_empty() {
        "Fix: start the node that offers it (no running node offers any service).".to_owned()
    } else {
        let list: Vec<String> = names().map(|service| format!("`{service}`")).collect();
        format!(
            "Fix: check the name; the services offered are: {}.",
            list.join(", ")
        )
    };
    Error::UnknownService {
        service: name.to_owned(),
        hint,
    }
}

/// The error sent back by a service, or by Zenoh.
fn failure_error(service: &str, error: &ReplyError) -> Error {
    match serde_json::from_slice::<Failure>(&error.payload().to_bytes()) {
        Ok(failure) => failure.into_error(service),
        Err(_) => Error::Transport(format!(
            "service `{service}`: {}",
            String::from_utf8_lossy(&error.payload().to_bytes())
        )),
    }
}
