//! Errors with stable neutral codes (the same codes as
//! mechfaber_cad_kernel.errors). Nothing above the interface may
//! branch on `kernel_code`: it travels for diagnostics only.

/// Neutral error codes. Numeric values are stable (C ABI); names equal the Python codes.
#[repr(i32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ErrorCode {
    /// Bad arguments the kernel detected (degenerate profile, zero length, an index past the list).
    InvalidInput = 1,
    /// The result has no material.
    Empty = 2,
    /// A size does not fit (fillet / chamfer / shell / offset radius, no room).
    TooLarge = 3,
    /// The result is not a sound closed solid.
    NotSolid = 4,
    /// The algorithm gave up.
    Failed = 5,
    /// The kernel lacks this capability or this case (never a silent fallback).
    Unsupported = 6,
    /// Exchange data could not be read (or was written by another kernel).
    ImportFailed = 7,
    /// A crash caught inside the kernel (panic).
    Internal = 8,
}

impl ErrorCode {
    pub fn as_str(self) -> &'static str {
        match self {
            ErrorCode::InvalidInput => "InvalidInput",
            ErrorCode::Empty => "Empty",
            ErrorCode::TooLarge => "TooLarge",
            ErrorCode::NotSolid => "NotSolid",
            ErrorCode::Failed => "Failed",
            ErrorCode::Unsupported => "Unsupported",
            ErrorCode::ImportFailed => "ImportFailed",
            ErrorCode::Internal => "Internal",
        }
    }

    pub fn from_i32(v: i32) -> Option<ErrorCode> {
        Some(match v {
            1 => ErrorCode::InvalidInput,
            2 => ErrorCode::Empty,
            3 => ErrorCode::TooLarge,
            4 => ErrorCode::NotSolid,
            5 => ErrorCode::Failed,
            6 => ErrorCode::Unsupported,
            7 => ErrorCode::ImportFailed,
            8 => ErrorCode::Internal,
            _ => return None,
        })
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct KernelError {
    pub code: ErrorCode,
    /// Human readable, starting with the operation's name.
    pub message: String,
    /// The kernel's own code (diagnostics only).
    pub kernel_code: String,
    /// A suggestion the kernel gave (e.g. a largest radius), if any.
    pub remedy: Option<String>,
}

impl KernelError {
    pub fn new(code: ErrorCode, message: impl Into<String>) -> KernelError {
        KernelError { code, message: message.into(), kernel_code: code.as_str().to_string(), remedy: None }
    }

    pub fn with_kernel_code(mut self, code: impl Into<String>) -> KernelError {
        self.kernel_code = code.into();
        self
    }

    pub fn invalid(op: &str, why: impl std::fmt::Display) -> KernelError {
        KernelError::new(ErrorCode::InvalidInput, format!("{op}: {why}"))
    }

    pub fn unsupported(kernel: &str, op: &str) -> KernelError {
        KernelError::new(ErrorCode::Unsupported, format!("{op}() is not available on kernel {kernel}"))
    }

    pub fn foreign(op: &str, theirs: &str, ours: &str) -> KernelError {
        KernelError::new(ErrorCode::InvalidInput, format!("{op}: a handle of kernel {theirs} given to kernel {ours}"))
            .with_kernel_code("ForeignKernel")
    }
}

impl std::fmt::Display for KernelError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} ({})", self.message, self.code.as_str())
    }
}

impl std::error::Error for KernelError {}

pub type KResult<T> = Result<T, KernelError>;
