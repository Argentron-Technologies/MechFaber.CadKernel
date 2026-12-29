//! solidcore errors -> neutral codes. The mapping is the Python adapter's
//! (mechfaber_cad_solidcore.kernel.neutral_code), so both paths classify a failure alike.

use mfcad_kernel::{ErrorCode, KResult, KernelError};
use solidcore::SolidError;
use solidcore_ops::error::Error as OpsError;

const SIZE_CODES: [&str; 10] = [
    "TooLarge",
    "NoRoom",
    "RoundTooSmall",
    "WallLeavesNoRoom",
    "SizeBelowResolution",
    "ChamferSizeInvalid",
    "FilletRefused",
    "Blend",
    "CornerUnsupported",
    "EdgeNotBlendable",
];

fn variant(debug: &str) -> String {
    debug.split(|c: char| !(c.is_alphanumeric() || c == '_')).next().unwrap_or("Error").to_string()
}

pub fn neutral_code(code: &str) -> ErrorCode {
    match code {
        "EmptyResult" | "Empty" | "EmptyRefuted" => ErrorCode::Empty,
        "NotSolidBecause" | "NotSolid" => ErrorCode::NotSolid,
        "StepParse" | "StepExport" | "BrepImport" | "BrepExport" => ErrorCode::ImportFailed,
        "Panic" | "Internal" => ErrorCode::Internal,
        "Argument" | "UnknownThread" | "InvalidInput" => ErrorCode::InvalidInput,
        c if SIZE_CODES.iter().any(|s| c.contains(s)) => ErrorCode::TooLarge,
        _ => ErrorCode::Failed,
    }
}

pub fn ops_err(op: &str, e: &OpsError) -> KernelError {
    let code = variant(&format!("{e:?}"));
    let remedy = e.remedy().map(|r| format!("{r:?}"));
    let mut k = KernelError::new(neutral_code(&code), format!("{op}: {e}")).with_kernel_code(code);
    k.remedy = remedy;
    k
}

pub fn kernel_err(op: &str, e: &SolidError) -> KernelError {
    let code = variant(&format!("{e:?}"));
    KernelError::new(neutral_code(&code), format!("{op}: {e}")).with_kernel_code(code)
}

pub fn ops<T>(op: &str, r: Result<T, OpsError>) -> KResult<T> {
    r.map_err(|e| ops_err(op, &e))
}

pub fn code(code: ErrorCode, kernel_code: &str, message: String) -> KernelError {
    KernelError::new(code, message).with_kernel_code(kernel_code)
}
