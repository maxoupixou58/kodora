//! The attachment rmw_zenoh puts on every message: its sequence number,
//! when it was sent, and the 16-byte id of its publisher (its GID).
//!
//! Written with Zenoh's serializer (`zenoh-ext`): two `i64` in little
//! endian, then the GID as a list of bytes, its length first (one byte: 16
//! is under 128, the length's LEB128 form is one byte).

use crate::RosError;

/// The length of a GID.
pub const GID_LEN: usize = 16;

/// What rmw_zenoh attaches to a message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Attachment {
    /// 1 for a publisher's first message, then one more each time.
    pub sequence: i64,
    /// When the message was sent, in nanoseconds since 1970 (UTC).
    pub timestamp: i64,
    /// The publisher's id.
    pub gid: [u8; GID_LEN],
}

impl Attachment {
    /// The attachment's bytes.
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut bytes = Vec::with_capacity(8 + 8 + 1 + GID_LEN);
        bytes.extend_from_slice(&self.sequence.to_le_bytes());
        bytes.extend_from_slice(&self.timestamp.to_le_bytes());
        bytes.push(GID_LEN as u8);
        bytes.extend_from_slice(&self.gid);
        bytes
    }

    /// Reads an attachment's bytes.
    pub fn from_bytes(bytes: &[u8]) -> Result<Self, RosError> {
        let bad = || RosError::BadAttachment(bytes.len());
        let (sequence, rest) = bytes.split_first_chunk::<8>().ok_or_else(bad)?;
        let (timestamp, rest) = rest.split_first_chunk::<8>().ok_or_else(bad)?;
        let (len, rest) = rest.split_first().ok_or_else(bad)?;
        if usize::from(*len) != GID_LEN {
            return Err(bad());
        }
        let gid = <[u8; GID_LEN]>::try_from(rest).map_err(|_| bad())?;
        Ok(Attachment {
            sequence: i64::from_le_bytes(*sequence),
            timestamp: i64::from_le_bytes(*timestamp),
            gid,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_attachment_is_written_and_read_back() {
        let attachment = Attachment {
            sequence: 3,
            timestamp: 1_700_000_000_123_456_789,
            gid: [7; GID_LEN],
        };
        let bytes = attachment.to_bytes();
        assert_eq!(bytes.len(), 33);
        assert_eq!(&bytes[..8], &[3, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(bytes[16], 16);
        assert_eq!(Attachment::from_bytes(&bytes).unwrap(), attachment);
    }

    #[test]
    fn a_wrong_attachment_is_refused() {
        assert!(Attachment::from_bytes(&[0; 10]).is_err());
        let mut bytes = Attachment {
            sequence: 1,
            timestamp: 0,
            gid: [0; GID_LEN],
        }
        .to_bytes();
        bytes[16] = 15;
        assert!(Attachment::from_bytes(&bytes).is_err());
        bytes[16] = 16;
        bytes.push(0);
        assert!(Attachment::from_bytes(&bytes).is_err());
    }
}
