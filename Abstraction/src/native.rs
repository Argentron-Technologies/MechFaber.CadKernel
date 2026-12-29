//! Tagged native bytes, byte-identical to mechfaber_cad_kernel.types.NativeBytes (and the format
//! MechFaber.CadKernel.SolidCore's LoadBrep reads): `CADKNB1\n`, a 4-byte little-endian header length,
//! `"<kernel_id>\n<kernel_version>\n"`, then the kernel's payload.

use crate::error::{ErrorCode, KResult, KernelError};

pub const NATIVE_MAGIC: &[u8; 8] = b"CADKNB1\n";

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NativeBytes {
    pub kernel_id: String,
    pub kernel_version: String,
    pub payload: Vec<u8>,
}

impl NativeBytes {
    pub fn to_bytes(&self) -> Vec<u8> {
        let head = format!("{}\n{}\n", self.kernel_id, self.kernel_version);
        let mut out = Vec::with_capacity(12 + head.len() + self.payload.len());
        out.extend_from_slice(NATIVE_MAGIC);
        out.extend_from_slice(&(head.len() as u32).to_le_bytes());
        out.extend_from_slice(head.as_bytes());
        out.extend_from_slice(&self.payload);
        out
    }

    /// The tagged value, `Ok(None)` for untagged bytes (a raw native file written before tagging).
    pub fn from_bytes(data: &[u8]) -> KResult<Option<NativeBytes>> {
        if !data.starts_with(NATIVE_MAGIC) {
            return Ok(None);
        }
        let bad = || KernelError::new(ErrorCode::ImportFailed, "native_decode: a truncated CADKNB1 header");
        let m = NATIVE_MAGIC.len();
        let n = u32::from_le_bytes(data.get(m..m + 4).ok_or_else(bad)?.try_into().map_err(|_| bad())?) as usize;
        let head = data.get(m + 4..m + 4 + n).ok_or_else(bad)?;
        let head = std::str::from_utf8(head).map_err(|_| bad())?;
        let mut parts = head.split('\n');
        let kernel_id = parts.next().unwrap_or("").to_string();
        let kernel_version = parts.next().unwrap_or("").to_string();
        Ok(Some(NativeBytes { kernel_id, kernel_version, payload: data[m + 4 + n..].to_vec() }))
    }

    /// The payload for kernel `id`: tagged bytes must name it (else ImportFailed / ForeignKernel),
    /// untagged bytes are taken as they are.
    pub fn payload_for(data: &[u8], id: &str) -> KResult<Vec<u8>> {
        match NativeBytes::from_bytes(data)? {
            None => Ok(data.to_vec()),
            Some(nb) if nb.kernel_id == id => Ok(nb.payload),
            Some(nb) => Err(KernelError::new(
                ErrorCode::ImportFailed,
                format!(
                    "native_decode: native data from kernel {:?} ({}), not {id}; rebuild it from its script",
                    nb.kernel_id, nb.kernel_version
                ),
            )
            .with_kernel_code("ForeignKernel")),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layout_matches_python() {
        // NativeBytes("solidcore", "v", b"xy").to_bytes() in mechfaber_cad_kernel.types
        let b = NativeBytes { kernel_id: "solidcore".into(), kernel_version: "v".into(), payload: b"xy".to_vec() }.to_bytes();
        assert_eq!(&b[..8], b"CADKNB1\n");
        assert_eq!(&b[8..12], &12u32.to_le_bytes());
        assert_eq!(&b[12..24], b"solidcore\nv\n");
        assert_eq!(&b[24..], b"xy");
        assert_eq!(NativeBytes::from_bytes(&b).unwrap().unwrap().payload, b"xy");
        assert_eq!(NativeBytes::payload_for(&b, "occt").unwrap_err().kernel_code, "ForeignKernel");
        assert_eq!(NativeBytes::payload_for(b"raw", "occt").unwrap(), b"raw");
    }
}
