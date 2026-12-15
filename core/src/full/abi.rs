//! Test-only exports for the host's suites (`test/core/suites/linear/`, the
//! core-backed stand-ins of classic's `amd-ordering.ts`, `mna.ts`,
//! `sparse-mna.ts` and `linear-system.ts`). Compiled only with the
//! `full-test` feature, so the shipped module exports none of these; not
//! part of the C ABI contract. Same shape as the MCU ports' lock-step
//! exports: a system is a boxed pointer, buffers are `bo_alloc` f64s.
//!
//! Every index and value crosses as an f64, so a fractional, negative or NaN
//! stamp index reaches the backend as classic's would (wasm's i32 coercion
//! would turn NaN into 0 on the way in).

use super::{Backend, BackendMode, LinearSystem};

/// A system and the buffers its last solve and info read back through.
pub struct FullSystem {
    sys: LinearSystem,
    x: Vec<f64>,
    info: [f64; 9],
    error: Vec<u8>,
}

unsafe fn system<'a>(h: *mut FullSystem) -> &'a mut FullSystem {
    &mut *h
}

/// Fill `out` (`n` f64s) with the AMD order of the CSR pattern `adj_ptr`
/// (`n + 1` f64s) / `adj_idx` (`nnz` f64s): `0`, or `-1` when the
/// postcondition fails (the order is not a permutation).
///
/// # Safety
/// Each pointer valid for its stated length.
#[no_mangle]
pub unsafe extern "C" fn full_amd_order(
    n: u32,
    adj_ptr: *const f64,
    adj_idx: *const f64,
    nnz: u32,
    out: *mut f64,
) -> i32 {
    let n = n as usize;
    let ptr: Vec<i32> = std::slice::from_raw_parts(adj_ptr, n + 1)
        .iter()
        .map(|&v| v as i32)
        .collect();
    let idx: Vec<i32> = if nnz == 0 {
        Vec::new()
    } else {
        std::slice::from_raw_parts(adj_idx, nnz as usize)
            .iter()
            .map(|&v| v as i32)
            .collect()
    };
    match super::amd::amd_order(n, &ptr, &idx) {
        Ok(order) => {
            let dst = std::slice::from_raw_parts_mut(out, n);
            for (d, &v) in dst.iter_mut().zip(&order) {
                *d = v as f64;
            }
            0
        }
        Err(_) => -1,
    }
}

/// [`super::SPARSE_BACKEND_THRESHOLD`], the size from which mode 0 of
/// [`full_sys_create`] picks the sparse backend.
#[no_mangle]
pub extern "C" fn full_sparse_threshold() -> u32 {
    super::SPARSE_BACKEND_THRESHOLD as u32
}

/// A new `size`-unknown system: `mode` 0 picks the backend by size (the
/// full path's own rule), 1 forces dense, 2 forces sparse.
#[no_mangle]
pub extern "C" fn full_sys_create(size: u32, mode: u32) -> *mut FullSystem {
    let mode = match mode {
        1 => BackendMode::Dense,
        2 => BackendMode::Sparse,
        _ => BackendMode::Auto,
    };
    Box::into_raw(Box::new(FullSystem {
        sys: LinearSystem::new(size as usize, mode),
        x: Vec::new(),
        info: [0.0; 9],
        error: Vec::new(),
    }))
}

/// # Safety
/// `h` from `full_sys_create`, not used afterwards.
#[no_mangle]
pub unsafe extern "C" fn full_sys_destroy(h: *mut FullSystem) {
    if !h.is_null() {
        drop(Box::from_raw(h));
    }
}

/// `1` dense, `2` sparse.
///
/// # Safety
/// `h` from `full_sys_create`.
#[no_mangle]
pub unsafe extern "C" fn full_sys_backend(h: *mut FullSystem) -> u32 {
    match system(h).sys.backend() {
        Backend::Dense => 1,
        Backend::Sparse => 2,
    }
}

/// # Safety
/// `h` from `full_sys_create`.
#[no_mangle]
pub unsafe extern "C" fn full_sys_clear(h: *mut FullSystem) {
    system(h).sys.clear();
}

/// # Safety
/// `h` from `full_sys_create`.
#[no_mangle]
pub unsafe extern "C" fn full_sys_add(h: *mut FullSystem, row: f64, col: f64, val: f64) {
    system(h).sys.add(row, col, val);
}

/// # Safety
/// `h` from `full_sys_create`.
#[no_mangle]
pub unsafe extern "C" fn full_sys_add_b(h: *mut FullSystem, row: f64, val: f64) {
    system(h).sys.add_b(row, val);
}

/// # Safety
/// `h` from `full_sys_create`.
#[no_mangle]
pub unsafe extern "C" fn full_sys_capture_base(h: *mut FullSystem) {
    system(h).sys.capture_base();
}

/// # Safety
/// `h` from `full_sys_create`.
#[no_mangle]
pub unsafe extern "C" fn full_sys_reset_to_base(h: *mut FullSystem) {
    system(h).sys.reset_to_base();
}

/// The sparse backend's slot watermark; `-1` on a dense system, which has
/// no pattern.
///
/// # Safety
/// `h` from `full_sys_create`.
#[no_mangle]
pub unsafe extern "C" fn full_sys_pattern_checkpoint(h: *mut FullSystem) -> f64 {
    match &system(h).sys {
        LinearSystem::Sparse(s) => s.pattern_checkpoint() as f64,
        LinearSystem::Dense(_) => -1.0,
    }
}

/// # Safety
/// `h` from `full_sys_create`.
#[no_mangle]
pub unsafe extern "C" fn full_sys_restore_pattern_checkpoint(h: *mut FullSystem, checkpoint: f64) {
    if let LinearSystem::Sparse(s) = &mut system(h).sys {
        if checkpoint >= 0.0 && checkpoint.fract() == 0.0 {
            s.restore_pattern_checkpoint(checkpoint as usize);
        }
    }
}

/// # Safety
/// `h` from `full_sys_create`.
#[no_mangle]
pub unsafe extern "C" fn full_sys_invalidate_factorization(h: *mut FullSystem) {
    if let LinearSystem::Sparse(s) = &mut system(h).sys {
        s.invalidate_factorization();
    }
}

fn publish(entry: &mut FullSystem, x: Vec<f64>) -> i32 {
    let len = x.len() as i32;
    entry.x = x;
    len
}

/// Solve with the stamped right-hand side; the solution's length (read it
/// with [`full_sys_x_ptr`]).
///
/// # Safety
/// `h` from `full_sys_create`.
#[no_mangle]
pub unsafe extern "C" fn full_sys_solve(h: *mut FullSystem) -> i32 {
    let entry = system(h);
    let x = entry.sys.solve();
    publish(entry, x)
}

/// Solve against `len` f64s at `rhs`: the solution's length, or `-8` when
/// `len` is not the system's size (message in [`full_sys_error_ptr`]).
///
/// # Safety
/// `h` from `full_sys_create`; `rhs` valid for `len` f64s.
#[no_mangle]
pub unsafe extern "C" fn full_sys_solve_rhs(h: *mut FullSystem, rhs: *const f64, len: u32) -> i32 {
    let entry = system(h);
    let rhs = if len == 0 {
        &[][..]
    } else {
        std::slice::from_raw_parts(rhs, len as usize)
    };
    match entry.sys.solve_rhs(rhs) {
        Ok(x) => publish(entry, x),
        Err(message) => {
            entry.error = message.into_bytes();
            -8
        }
    }
}

/// # Safety
/// `h` from `full_sys_create`.
#[no_mangle]
pub unsafe extern "C" fn full_sys_x_ptr(h: *mut FullSystem) -> *const f64 {
    system(h).x.as_ptr()
}

/// `[singular, illConditioned, rank, minScaledPivot, relativeResidual,
/// nonFinite, factorizationCount, factorizationReuseCount,
/// refactorizationCount]` as of the last solve; the counters are read fresh.
///
/// # Safety
/// `h` from `full_sys_create`.
#[no_mangle]
pub unsafe extern "C" fn full_sys_info(h: *mut FullSystem) -> *const f64 {
    let entry = system(h);
    let info = entry.sys.last_solve_info();
    let (factorizations, reuses, refactorizations) = entry.sys.counters();
    entry.info = [
        info.singular as u8 as f64,
        info.ill_conditioned as u8 as f64,
        info.rank as f64,
        info.min_scaled_pivot,
        info.relative_residual,
        info.non_finite as u8 as f64,
        factorizations as f64,
        reuses as f64,
        refactorizations as f64,
    ];
    entry.info.as_ptr()
}

/// # Safety
/// `h` from `full_sys_create`.
#[no_mangle]
pub unsafe extern "C" fn full_sys_error_ptr(h: *mut FullSystem) -> *const u8 {
    system(h).error.as_ptr()
}

/// # Safety
/// `h` from `full_sys_create`.
#[no_mangle]
pub unsafe extern "C" fn full_sys_error_len(h: *mut FullSystem) -> u32 {
    system(h).error.len() as u32
}

thread_local! {
    /// The last [`full_engine_solve`] failure's message (UTF-8).
    static ENGINE_ERROR: std::cell::RefCell<Vec<u8>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// W6-A1 item 1: the full path's solve of engine `h`'s present state
/// (`crate::engine::Engine::full_solve`, from 0 V when `cold` is 1) into
/// `out` (`n` f64s, one per node; `NaN` where a node is not an unknown of
/// the full system). Returns the iterations run, `-1` for an unusable
/// handle or a wrong `n`, `-2` when the solve fails ([`full_engine_error_ptr`]
/// and [`full_engine_error_len`] read its message).
///
/// # Safety
/// `out` valid for `n` f64s.
#[no_mangle]
pub unsafe extern "C" fn full_engine_solve(h: u32, cold: u32, out: *mut f64, n: u32) -> i32 {
    let result = crate::abi::with_engine(h, None, |e| Some(e.full_solve(cold == 1)));
    match result {
        None => -1,
        Some(Ok((x, iterations))) => {
            if x.len() != n as usize {
                return -1;
            }
            std::slice::from_raw_parts_mut(out, n as usize).copy_from_slice(&x);
            iterations as i32
        }
        Some(Err(message)) => {
            ENGINE_ERROR.with(|e| *e.borrow_mut() = message.into_bytes());
            -2
        }
    }
}

/// The last [`full_engine_solve`] failure's message bytes.
#[no_mangle]
pub extern "C" fn full_engine_error_ptr() -> *const u8 {
    ENGINE_ERROR.with(|e| e.borrow().as_ptr())
}

/// The last [`full_engine_solve`] failure's message length.
#[no_mangle]
pub extern "C" fn full_engine_error_len() -> u32 {
    ENGINE_ERROR.with(|e| e.borrow().len() as u32)
}
