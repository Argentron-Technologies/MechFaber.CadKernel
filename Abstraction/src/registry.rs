//! Kernel selection by id: a registry of constructors. Implementations register themselves (or a
//! binding registers the ones it links); `create(id)` makes one.

use std::collections::BTreeMap;
use std::sync::{Arc, OnceLock, RwLock};

use crate::error::{ErrorCode, KResult, KernelError};
use crate::kernel::ICadKernel;

pub type Constructor = fn() -> KResult<Box<dyn ICadKernel>>;

fn table() -> &'static RwLock<BTreeMap<&'static str, Constructor>> {
    static T: OnceLock<RwLock<BTreeMap<&'static str, Constructor>>> = OnceLock::new();
    T.get_or_init(|| RwLock::new(BTreeMap::new()))
}

fn instances() -> &'static RwLock<BTreeMap<&'static str, Arc<dyn ICadKernel>>> {
    static T: OnceLock<RwLock<BTreeMap<&'static str, Arc<dyn ICadKernel>>>> = OnceLock::new();
    T.get_or_init(|| RwLock::new(BTreeMap::new()))
}

/// Registers (or replaces) the constructor for `id`.
pub fn register(id: &'static str, ctor: Constructor) {
    table().write().unwrap_or_else(|e| e.into_inner()).insert(id, ctor);
}

/// The registered kernel ids, sorted.
pub fn available() -> Vec<&'static str> {
    table().read().unwrap_or_else(|e| e.into_inner()).keys().copied().collect()
}

/// A new kernel instance for `id`.
pub fn create(id: &str) -> KResult<Box<dyn ICadKernel>> {
    let ctor = table().read().unwrap_or_else(|e| e.into_inner()).get(id).copied();
    match ctor {
        Some(c) => c(),
        None => Err(KernelError::new(
            ErrorCode::InvalidInput,
            format!("select: no kernel {id:?} (available: {:?})", available()),
        )),
    }
}

/// The shared instance for `id` (made on first use). Kernels are stateless values, so one per
/// process serves every caller and thread.
pub fn shared(id: &str) -> KResult<Arc<dyn ICadKernel>> {
    if let Some(k) = instances().read().unwrap_or_else(|e| e.into_inner()).get(id) {
        return Ok(k.clone());
    }
    let k: Arc<dyn ICadKernel> = Arc::from(create(id)?);
    let key = k.id();
    let mut w = instances().write().unwrap_or_else(|e| e.into_inner());
    Ok(w.entry(key).or_insert(k).clone())
}
