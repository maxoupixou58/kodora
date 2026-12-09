//! Metadata attached to every published message.
//!
//! It lets a subscriber check that the publisher uses the same message type,
//! and name the publisher in the error message when it does not.
//!
//! Format (version 1), all integers little endian:
//!
//! | bytes | content                               |
//! |-------|---------------------------------------|
//! | 1     | format version (`1`)                  |
//! | 8     | schema fingerprint (`u64`)            |
//! | 2 + n | publisher node name (`u16` length)    |
//! | 2 + n | full schema signature (`u16` length)  |

const VERSION: u8 = 1;

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Metadata {
    pub fingerprint: u64,
    pub node: String,
    pub signature: String,
}

impl Metadata {
    pub fn encode(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(13 + self.node.len() + self.signature.len());
        out.push(VERSION);
        out.extend_from_slice(&self.fingerprint.to_le_bytes());
        push_text(&mut out, &self.node);
        push_text(&mut out, &self.signature);
        out
    }

    pub fn decode(bytes: &[u8]) -> Result<Self, &'static str> {
        let (&version, rest) = bytes.split_first().ok_or("empty metadata")?;
        if version != VERSION {
            return Err(
                "unsupported metadata version (is every node using the same Kodora version?)",
            );
        }
        let (fingerprint, rest) = rest.split_first_chunk::<8>().ok_or("truncated metadata")?;
        let (node, rest) = read_text(rest)?;
        let (signature, _) = read_text(rest)?;
        Ok(Self {
            fingerprint: u64::from_le_bytes(*fingerprint),
            node,
            signature,
        })
    }
}

fn push_text(out: &mut Vec<u8>, text: &str) {
    // Texts longer than 65535 bytes are cut (at a character boundary): this
    // metadata is only used for error messages.
    let mut end = text.len().min(usize::from(u16::MAX));
    while !text.is_char_boundary(end) {
        end -= 1;
    }
    // `end` fits in a u16 thanks to the `min` above.
    out.extend_from_slice(&(end as u16).to_le_bytes());
    out.extend_from_slice(&text.as_bytes()[..end]);
}

fn read_text(bytes: &[u8]) -> Result<(String, &[u8]), &'static str> {
    let (len, rest) = bytes.split_first_chunk::<2>().ok_or("truncated metadata")?;
    let len = usize::from(u16::from_le_bytes(*len));
    if rest.len() < len {
        return Err("truncated metadata");
    }
    let (text, rest) = rest.split_at(len);
    let text = std::str::from_utf8(text).map_err(|_| "metadata is not valid UTF-8")?;
    Ok((text.to_owned(), rest))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip() {
        let meta = Metadata {
            fingerprint: 0x0123_4567_89ab_cdef,
            node: "talker".into(),
            signature: "Chatter(text: str, count: int)".into(),
        };
        assert_eq!(Metadata::decode(&meta.encode()).unwrap(), meta);
    }

    #[test]
    fn rejects_garbage() {
        assert!(Metadata::decode(&[]).is_err());
        assert!(Metadata::decode(&[2, 0, 0]).is_err());
        assert!(Metadata::decode(&[1, 0, 0, 0, 0, 0, 0, 0, 0, 5, 0, b'a']).is_err());
    }
}
