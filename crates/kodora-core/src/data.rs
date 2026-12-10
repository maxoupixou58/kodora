//! Data that a node offers to the tools, sent on request: for example the
//! simulated world (`kd/@sim/world`), which the window needs to draw it.

use std::time::Duration;

use zenoh::Wait;
use zenoh::query::QueryTarget;

use crate::error::Result;
use crate::names::normalize_topic;
use crate::node::Node;

/// Zenoh key of the data `name` (`sim/world` gives `kd/@sim/world`).
pub(crate) fn data_key(name: &str) -> Result<String> {
    let name = normalize_topic(name)?;
    Ok(format!("kd/@{}", &name[1..]))
}

/// Data offered with [`Node::offer`]. Dropping it withdraws the offer.
pub struct Offer {
    _queryable: zenoh::query::Queryable<()>,
}

impl Node {
    /// Answers the tools asking for `name` (letters, digits, `_` and `/`)
    /// with what `answer` returns.
    pub fn offer(
        &self,
        name: &str,
        answer: impl Fn() -> Vec<u8> + Send + Sync + 'static,
    ) -> Result<Offer> {
        let key = data_key(name)?;
        let reply_key = key.clone();
        let queryable = self
            .session()
            .declare_queryable(key)
            .callback(move |query| {
                // A tool that stopped waiting is not a problem of this node.
                let _ = query.reply(&reply_key, answer()).wait();
            })
            .wait()?;
        Ok(Offer {
            _queryable: queryable,
        })
    }

    /// Asks for the data `name`, waiting up to `timeout`. `None` when
    /// nobody offers it.
    pub fn fetch(&self, name: &str, timeout: Duration) -> Result<Option<Vec<u8>>> {
        let replies = self
            .session()
            .get(data_key(name)?)
            .target(QueryTarget::BestMatching)
            .timeout(timeout)
            .wait()?;
        while let Ok(reply) = replies.recv() {
            if let Ok(sample) = reply.result() {
                return Ok(Some(sample.payload().to_bytes().into_owned()));
            }
        }
        Ok(None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keys_are_internal() {
        assert_eq!(data_key("sim/world").unwrap(), "kd/@sim/world");
        assert_eq!(data_key("/logs").unwrap(), "kd/@logs");
        assert!(data_key("sim world").is_err());
    }
}
