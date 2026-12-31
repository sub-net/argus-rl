//! Autofocus and motorized optical zoom lens driver (`/dev/nvt_isp` `ISPT_ITEM_MOTOR_*`
//! and `AFT_ITEM_*`).
//!
//! Reference: `abi-spec/12-ptz-af-lighting.md` §4, §6.2:
//! - CRITICAL ABI rule (§4.2): For `ISPT_ITEM_MOTOR_{IRIS,FOCUS,ZOOM,MISC}`, the
//!   first `u32` at offset `0x00` is `cmd_type` (NOT `isp_id`).
//! - CRITICAL SET rule (§4.2): `nvt_isp.ko` NEVER calls `copy_to_user()` on SET
//!   (`0x4004xxxx`); outputs must always be queried via a subsequent GET ioctl.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use crate::isp::{IspControl, IspDevice, IspU32Param};
use crate::ptz::{PanDir, PanTiltDriver, PtzBusy, PtzCapabilities, PtzPosition, TiltDir};
use crate::{BoardError, Result};

// ============================================================================
// `/dev/nvt_isp` Motor Control Ioctls (magic `'c'` = 0x63, `12` §4.2)
// ============================================================================

pub const ISPT_ITEM_MOTOR_IRIS_GET: u32 = 0xc004_6328;
pub const ISPT_ITEM_MOTOR_IRIS_SET: u32 = 0x4004_6328;
pub const ISPT_ITEM_MOTOR_FOCUS_GET: u32 = 0xc004_6329;
pub const ISPT_ITEM_MOTOR_FOCUS_SET: u32 = 0x4004_6329;
pub const ISPT_ITEM_MOTOR_ZOOM_GET: u32 = 0xc004_632a;
pub const ISPT_ITEM_MOTOR_ZOOM_SET: u32 = 0x4004_632a;
pub const ISPT_ITEM_MOTOR_MISC_GET: u32 = 0xc004_632b;
pub const ISPT_ITEM_MOTOR_MISC_SET: u32 = 0x4004_632b;
pub const ISPT_ITEM_VA_DATA_GET: u32 = 0xc004_631e;
pub const ISPT_ITEM_VA_INDEP_DATA_GET: u32 = 0xc004_631f;

/// Exact payload sizes from `nvt_isp.ko` `ispt_info` (`12` §4.2–4.3, §6.3).
pub const ISPT_MOTOR_CMD_SIZE: usize = 20;
pub const ISPT_MOTOR_MISC_CMD_SIZE: usize = 132;
pub const ISPT_VA_DATA_SIZE: usize = 2052; // 0x804
pub const ISPT_VA_INDEP_DATA_SIZE: usize = 164; // 0xa4

/// Motor async motion busy kernel error code (`-73` / `0xffffffb7`, `12` §4.2).
pub const MOTOR_ERR_ASYNC_BUSY: i32 = -73;
/// Maximum AN41908-driven IR-cut pulse duration in milliseconds (`12` §4.2C).
pub const MOTOR_IRCUT_MAX_PULSE_MS: u32 = 1000;

/// Focus sub-commands (`ISPT_ITEM_MOTOR_FOCUS`, `12` §4.2A).
pub const MOTOR_FOCUS_GET_SPEED: u32 = 1;
pub const MOTOR_FOCUS_GET_FOCAL_LEN: u32 = 2;
pub const MOTOR_FOCUS_GET_RANGE: u32 = 3;
pub const MOTOR_FOCUS_GET_POS: u32 = 4;
pub const MOTOR_FOCUS_GET_BUSY: u32 = 5;
pub const MOTOR_FOCUS_GET_ASYNC_STATE: u32 = 6;
pub const MOTOR_FOCUS_SET_INIT: u32 = 1;
pub const MOTOR_FOCUS_SET_SPEED: u32 = 2;
pub const MOTOR_FOCUS_SET_ASSIGN_POS: u32 = 3;
pub const MOTOR_FOCUS_SET_FOCAL_LEN: u32 = 4;
pub const MOTOR_FOCUS_SET_POS_SYNC: u32 = 5;
pub const MOTOR_FOCUS_SET_POS_ASYNC: u32 = 6;
pub const MOTOR_FOCUS_SET_CONT_MOVE: u32 = 7;
pub const MOTOR_FOCUS_SET_STOP: u32 = 8;

/// Zoom sub-commands (`ISPT_ITEM_MOTOR_ZOOM`, `12` §4.2B).
pub const MOTOR_ZOOM_GET_SPEED: u32 = 1;
pub const MOTOR_ZOOM_GET_SECTION: u32 = 2;
pub const MOTOR_ZOOM_GET_MAX_SECTION: u32 = 3;
pub const MOTOR_ZOOM_GET_POS: u32 = 4;
pub const MOTOR_ZOOM_GET_BUSY: u32 = 5;
pub const MOTOR_ZOOM_SET_INIT: u32 = 1;
pub const MOTOR_ZOOM_SET_SPEED: u32 = 2;
pub const MOTOR_ZOOM_SET_ASSIGN_POS: u32 = 3;
pub const MOTOR_ZOOM_SET_SECTION: u32 = 4;
pub const MOTOR_ZOOM_SET_POS: u32 = 5;
pub const MOTOR_ZOOM_SET_CONT_MOVE: u32 = 6;
pub const MOTOR_ZOOM_SET_STOP: u32 = 7;
pub const MOTOR_ZOOM_SET_POS_CALIB: u32 = 8;

/// Misc sub-commands (`ISPT_ITEM_MOTOR_MISC`, `12` §4.2C).
pub const MOTOR_MISC_GET_DRIVER_NAME: u32 = 1;
pub const MOTOR_MISC_GET_CAPABILITY: u32 = 2;
pub const MOTOR_MISC_GET_BACKLASH: u32 = 6;
pub const MOTOR_MISC_GET_IRCUT_STATE: u32 = 7;
pub const MOTOR_MISC_SET_IRCUT: u32 = 5;

// ============================================================================
// `/dev/nvt_isp` Autofocus Ioctls (magic `'f'` = 0x66, `12` §4.3)
// ============================================================================

pub const AFT_ITEM_ENABLE_GET: u32 = 0xc004_661f;
pub const AFT_ITEM_ENABLE_SET: u32 = 0x4004_661f;
pub const AFT_ITEM_STEP_SIZE_GET: u32 = 0xc004_6625;
pub const AFT_ITEM_STEP_SIZE_SET: u32 = 0x4004_6625;
pub const AFT_ITEM_RETRIGGER_SET: u32 = 0x4004_6629;
pub const AFT_ITEM_EXEC_STATUS_GET: u32 = 0xc004_662b;
pub const AFT_ITEM_SEN_RESOLUTION_GET: u32 = 0xc004_662c;
pub const AFT_ITEM_SEN_RESOLUTION_SET: u32 = 0x4004_662c;
pub const AFT_ITEM_BACKLASH_COMP_GET: u32 = 0xc004_6630;
pub const AFT_ITEM_BACKLASH_COMP_SET: u32 = 0x4004_6630;

// ============================================================================
// Exact `[V]` `#[repr(C)]` Kernel ABI Structs
// ============================================================================

/// 20-byte (`0x14`) payload for `ISPT_ITEM_MOTOR_{IRIS,FOCUS,ZOOM}` (`12` §4.2).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IsptMotorCmd {
    /// `0x00`: Motor sub-command enum (`cmd_type`, NOT `isp_id`).
    pub cmd_type: u32,
    /// `0x04`: Input arguments `arg[0..2]`.
    pub arg: [u32; 2],
    /// `0x0c`: GET output values `data[0..2]` (NOT copied back on SET!).
    pub data: [u32; 2],
}

const _: () = assert!(std::mem::size_of::<IsptMotorCmd>() == ISPT_MOTOR_CMD_SIZE);
const _: () = assert!(std::mem::offset_of!(IsptMotorCmd, cmd_type) == 0x00);
const _: () = assert!(std::mem::offset_of!(IsptMotorCmd, arg) == 0x04);
const _: () = assert!(std::mem::offset_of!(IsptMotorCmd, data) == 0x0c);

/// 132-byte (`0x84`) payload for `ISPT_ITEM_MOTOR_MISC` (`12` §4.2).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IsptMotorMiscCmd {
    /// `0x00`: Misc sub-command enum (`cmd_type`, NOT `isp_id`).
    pub cmd_type: u32,
    /// `0x04`: Input words `arg[0..16]`.
    pub arg: [u32; 16],
    /// `0x44`: GET output words `data[0..16]` (NOT copied back on SET!).
    pub data: [u32; 16],
}

const _: () = assert!(std::mem::size_of::<IsptMotorMiscCmd>() == ISPT_MOTOR_MISC_CMD_SIZE);
const _: () = assert!(std::mem::offset_of!(IsptMotorMiscCmd, cmd_type) == 0x00);
const _: () = assert!(std::mem::offset_of!(IsptMotorMiscCmd, arg) == 0x04);
const _: () = assert!(std::mem::offset_of!(IsptMotorMiscCmd, data) == 0x44);

/// 16-byte payload for `AFT_ITEM_STEP_SIZE` (`0x25`, `12` §4.3).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AftStepSize {
    pub id: u32,
    pub rough: u32,
    pub fine: u32,
    pub final_step: u32,
}

const _: () = assert!(std::mem::size_of::<AftStepSize>() == 16);
const _: () = assert!(std::mem::offset_of!(AftStepSize, id) == 0x00);
const _: () = assert!(std::mem::offset_of!(AftStepSize, rough) == 0x04);
const _: () = assert!(std::mem::offset_of!(AftStepSize, fine) == 0x08);
const _: () = assert!(std::mem::offset_of!(AftStepSize, final_step) == 0x0c);

/// 20-byte payload for `AFT_ITEM_EXEC_STATUS` (`0x2b`, `12` §4.3).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AftExecStatus {
    pub id: u32,
    pub status: u32,
    pub reserved: [u32; 3],
}

const _: () = assert!(std::mem::size_of::<AftExecStatus>() == 20);
const _: () = assert!(std::mem::offset_of!(AftExecStatus, id) == 0x00);
const _: () = assert!(std::mem::offset_of!(AftExecStatus, status) == 0x04);
const _: () = assert!(std::mem::offset_of!(AftExecStatus, reserved) == 0x08);

/// 2052-byte (`0x804`) verified `[V]` SOA payload for `ISPT_ITEM_VA_DATA` (`0xc004631e`, `12` §4.3, §6.3).
///
/// Contains `id: u32` followed by 8 contiguous `[u32; 64]` (8×8 grid) arrays:
/// 4 filter energy banks (`g1_h`, `g1_v`, `g2_h`, `g2_v`) and 4 pixel-count banks (`*_cnt`).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IsptVaData {
    /// `0x000`: Input ISP channel ID (`0..=4`; `0` on primary sensor).
    pub id: u32,
    /// `0x004`: Filter group 1 horizontal sharpness (8×8 grid).
    pub g1_h: [u32; 64],
    /// `0x104`: Filter group 1 vertical sharpness (8×8 grid).
    pub g1_v: [u32; 64],
    /// `0x204`: Filter group 2 horizontal sharpness (8×8 grid).
    pub g2_h: [u32; 64],
    /// `0x304`: Filter group 2 vertical sharpness (8×8 grid).
    pub g2_v: [u32; 64],
    /// `0x404`: Filter group 1 horizontal contributing pixel counts (8×8 grid).
    pub g1_h_cnt: [u32; 64],
    /// `0x504`: Filter group 1 vertical contributing pixel counts (8×8 grid).
    pub g1_v_cnt: [u32; 64],
    /// `0x604`: Filter group 2 horizontal contributing pixel counts (8×8 grid).
    pub g2_h_cnt: [u32; 64],
    /// `0x704`: Filter group 2 vertical contributing pixel counts (8×8 grid).
    pub g2_v_cnt: [u32; 64],
}

const _: () = assert!(std::mem::size_of::<IsptVaData>() == ISPT_VA_DATA_SIZE);
const _: () = assert!(std::mem::offset_of!(IsptVaData, id) == 0x000);
const _: () = assert!(std::mem::offset_of!(IsptVaData, g1_h) == 0x004);
const _: () = assert!(std::mem::offset_of!(IsptVaData, g1_v) == 0x104);
const _: () = assert!(std::mem::offset_of!(IsptVaData, g2_h) == 0x204);
const _: () = assert!(std::mem::offset_of!(IsptVaData, g2_v) == 0x304);
const _: () = assert!(std::mem::offset_of!(IsptVaData, g1_h_cnt) == 0x404);
const _: () = assert!(std::mem::offset_of!(IsptVaData, g1_v_cnt) == 0x504);
const _: () = assert!(std::mem::offset_of!(IsptVaData, g2_h_cnt) == 0x604);
const _: () = assert!(std::mem::offset_of!(IsptVaData, g2_v_cnt) == 0x704);

impl IsptVaData {
    pub const fn zeroed(isp_id: u32) -> Self {
        Self {
            id: isp_id,
            g1_h: [0; 64],
            g1_v: [0; 64],
            g2_h: [0; 64],
            g2_v: [0; 64],
            g1_h_cnt: [0; 64],
            g1_v_cnt: [0; 64],
            g2_h_cnt: [0; 64],
            g2_v_cnt: [0; 64],
        }
    }

    /// Compute combined 8×8 VA sharpness score (`g1_h + g1_v + g2_h + g2_v`, `12` §4.3).
    pub fn sharpness_grid(&self) -> [u32; 64] {
        let mut out = [0u32; 64];
        for (i, slot) in out.iter_mut().enumerate() {
            *slot = self.g1_h[i]
                .saturating_add(self.g1_v[i])
                .saturating_add(self.g2_h[i])
                .saturating_add(self.g2_v[i]);
        }
        out
    }

    /// Alias for [`Self::sharpness_grid`] returning the combined 8×8 VA sharpness grid.
    pub fn grid_8x8(&self) -> [u32; 64] {
        self.sharpness_grid()
    }
}

/// 164-byte (`0xa4`) verified `[V]` SOA payload for `ISPT_ITEM_VA_INDEP_DATA` (`0xc004631f`, `12` §6.3).
///
/// Contains `id: u32` followed by 8 contiguous `[u32; 5]` arrays across the 5 independent
/// ROI windows (`g1_h`, `g1_v`, `g2_h`, `g2_v` sharpness + `*_cnt` pixel counts).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IsptVaIndepData {
    /// `0x00`: Input ISP channel ID (`0..=4`; `0` on primary sensor).
    pub id: u32,
    /// `0x04`: Filter group 1 horizontal sharpness (5 independent ROI windows).
    pub g1_h: [u32; 5],
    /// `0x18`: Filter group 1 vertical sharpness (5 independent ROI windows).
    pub g1_v: [u32; 5],
    /// `0x2c`: Filter group 2 horizontal sharpness (5 independent ROI windows).
    pub g2_h: [u32; 5],
    /// `0x40`: Filter group 2 vertical sharpness (5 independent ROI windows).
    pub g2_v: [u32; 5],
    /// `0x54`: Filter group 1 horizontal pixel counts (5 independent ROI windows).
    pub g1_h_cnt: [u32; 5],
    /// `0x68`: Filter group 1 vertical pixel counts (5 independent ROI windows).
    pub g1_v_cnt: [u32; 5],
    /// `0x7c`: Filter group 2 horizontal pixel counts (5 independent ROI windows).
    pub g2_h_cnt: [u32; 5],
    /// `0x90`: Filter group 2 vertical pixel counts (5 independent ROI windows).
    pub g2_v_cnt: [u32; 5],
}

const _: () = assert!(std::mem::size_of::<IsptVaIndepData>() == ISPT_VA_INDEP_DATA_SIZE);
const _: () = assert!(std::mem::offset_of!(IsptVaIndepData, id) == 0x00);
const _: () = assert!(std::mem::offset_of!(IsptVaIndepData, g1_h) == 0x04);
const _: () = assert!(std::mem::offset_of!(IsptVaIndepData, g1_v) == 0x18);
const _: () = assert!(std::mem::offset_of!(IsptVaIndepData, g2_h) == 0x2c);
const _: () = assert!(std::mem::offset_of!(IsptVaIndepData, g2_v) == 0x40);
const _: () = assert!(std::mem::offset_of!(IsptVaIndepData, g1_h_cnt) == 0x54);
const _: () = assert!(std::mem::offset_of!(IsptVaIndepData, g1_v_cnt) == 0x68);
const _: () = assert!(std::mem::offset_of!(IsptVaIndepData, g2_h_cnt) == 0x7c);
const _: () = assert!(std::mem::offset_of!(IsptVaIndepData, g2_v_cnt) == 0x90);

impl IsptVaIndepData {
    pub const fn zeroed(isp_id: u32) -> Self {
        Self {
            id: isp_id,
            g1_h: [0; 5],
            g1_v: [0; 5],
            g2_h: [0; 5],
            g2_v: [0; 5],
            g1_h_cnt: [0; 5],
            g1_v_cnt: [0; 5],
            g2_h_cnt: [0; 5],
            g2_v_cnt: [0; 5],
        }
    }

    /// Combined sharpness score (`g1_h + g1_v + g2_h + g2_v`) for independent ROI window `win_idx` (`0..5`).
    pub fn window_sum(&self, win_idx: usize) -> Option<u64> {
        if win_idx >= 5 {
            return None;
        }
        Some(
            u64::from(self.g1_h[win_idx])
                .saturating_add(u64::from(self.g1_v[win_idx]))
                .saturating_add(u64::from(self.g2_h[win_idx]))
                .saturating_add(u64::from(self.g2_v[win_idx])),
        )
    }

    /// Sum of combined sharpness scores across all 5 independent ROI windows.
    pub fn total_score(&self) -> u64 {
        (0..5).fold(0u64, |acc, idx| {
            acc.saturating_add(self.window_sum(idx).unwrap_or(0))
        })
    }
}

// ============================================================================
// Hardware VA Focus-Score Evaluator (`12-ptz-af-lighting.md` §6.3)
// ============================================================================

/// Default center-weighted 8x8 focus metering weights (center 4x4 = 4, ring = 2, border = 1).
pub const DEFAULT_VA_CENTER_WEIGHTS: [u8; 64] = [
    1, 1, 1, 1, 1, 1, 1, 1, //
    1, 2, 2, 2, 2, 2, 2, 1, //
    1, 2, 4, 4, 4, 4, 2, 1, //
    1, 2, 4, 4, 4, 4, 2, 1, //
    1, 2, 4, 4, 4, 4, 2, 1, //
    1, 2, 4, 4, 4, 4, 2, 1, //
    1, 2, 2, 2, 2, 2, 2, 1, //
    1, 1, 1, 1, 1, 1, 1, 1,
];

/// Evaluated sharpness metrics derived from an 8x8 `ISPT_ITEM_VA_DATA` readout.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VaFocusMetrics {
    /// Weighted sharpness score across the 8x8 VA grid (primary contrast-AF objective).
    pub weighted_score: u64,
    /// Unweighted sum of all 64 VA cells.
    pub total_score: u64,
    /// Highest single-cell sharpness value in the 8x8 grid.
    pub peak_cell: u32,
    /// Per-cell combined sharpness (`g1_h + g1_v + g2_h + g2_v`).
    pub grid: [u32; 64],
}

/// Abstract focus-sharpness source used by [`AfPtzCoordinator::run_contrast_af`].
pub trait FocusScoreSource {
    fn measure_score(&self) -> Result<u64>;
}

/// Read-only hardware contrast-AF sharpness evaluator over `/dev/nvt_isp` VA stats
/// (`ISPT_ITEM_VA_DATA` `0xc004631e` & `ISPT_ITEM_VA_INDEP_DATA` `0xc004631f`).
#[derive(Debug, Clone)]
pub struct NvtIspVaStats<I> {
    isp: I,
    isp_id: u32,
    weights: [u8; 64],
    samples: usize,
    sample_delay: Duration,
}

impl<I: IspControl> NvtIspVaStats<I> {
    /// Create a center-weighted VA evaluator reading ISP channel `isp_id` (`0`).
    pub fn new(isp: I, isp_id: u32) -> Self {
        Self {
            isp,
            isp_id,
            weights: DEFAULT_VA_CENTER_WEIGHTS,
            samples: 1,
            sample_delay: Duration::ZERO,
        }
    }

    /// Override the 8x8 metering weights (matching `AFT_ITEM_WIN_WEIGHT` layout).
    pub fn with_weights(mut self, weights: [u8; 64]) -> Self {
        self.weights = weights;
        self
    }

    /// Average `samples` (`>= 1`) consecutive VA reads spaced by `sample_delay`.
    pub fn with_samples(mut self, samples: usize, sample_delay: Duration) -> Self {
        self.samples = samples.max(1);
        self.sample_delay = sample_delay;
        self
    }

    pub fn read_va_data(&self) -> Result<IsptVaData> {
        self.isp.get_va_data(self.isp_id)
    }

    pub fn read_va_indep_data(&self) -> Result<IsptVaIndepData> {
        self.isp.get_va_indep_data(self.isp_id)
    }

    /// Pure sharpness scoring over an already-fetched [`IsptVaData`] buffer.
    pub fn evaluate_va_data(&self, va: &IsptVaData) -> VaFocusMetrics {
        let grid = va.sharpness_grid();
        self.evaluate_grid(&grid)
    }

    /// Pure sharpness scoring over a pre-aggregated 8x8 grid.
    pub fn evaluate_grid(&self, grid: &[u32; 64]) -> VaFocusMetrics {
        let mut weighted_score: u64 = 0;
        let mut total_score: u64 = 0;
        let mut peak_cell: u32 = 0;
        for (&cell, &w) in grid.iter().zip(self.weights.iter()) {
            if cell > peak_cell {
                peak_cell = cell;
            }
            let c64 = u64::from(cell);
            total_score = total_score.saturating_add(c64);
            weighted_score = weighted_score.saturating_add(c64.saturating_mul(u64::from(w)));
        }
        VaFocusMetrics {
            weighted_score,
            total_score,
            peak_cell,
            grid: *grid,
        }
    }

    /// Sample `/dev/nvt_isp` `ISPT_ITEM_VA_DATA` (`self.samples` reads averaged) and score.
    pub fn measure_focus_score(&self) -> Result<VaFocusMetrics> {
        if self.samples <= 1 {
            let va = self.read_va_data()?;
            return Ok(self.evaluate_va_data(&va));
        }

        let mut acc = [0u64; 64];
        for idx in 0..self.samples {
            if idx > 0 && !self.sample_delay.is_zero() {
                std::thread::sleep(self.sample_delay);
            }
            let va = self.read_va_data()?;
            let grid = va.sharpness_grid();
            for (slot, &val) in acc.iter_mut().zip(grid.iter()) {
                *slot = slot.saturating_add(u64::from(val));
            }
        }
        let n = self.samples as u64;
        let mut avg = [0u32; 64];
        for (slot, &sum) in avg.iter_mut().zip(acc.iter()) {
            *slot = (sum / n).min(u64::from(u32::MAX)) as u32;
        }
        Ok(self.evaluate_grid(&avg))
    }

    /// Read independent ROI window `win_idx` (`0..5`) sharpness sum via `ISPT_ITEM_VA_INDEP_DATA`.
    pub fn measure_indep_window(&self, win_idx: usize) -> Result<u64> {
        let indep = self.read_va_indep_data()?;
        indep.window_sum(win_idx).ok_or_else(|| {
            BoardError::InvalidArgument(format!(
                "VA indep window index {win_idx} out of range 0..5"
            ))
        })
    }
}

impl<I: IspControl> FocusScoreSource for NvtIspVaStats<I> {
    fn measure_score(&self) -> Result<u64> {
        Ok(self.measure_focus_score()?.weighted_score)
    }
}

// ============================================================================
// Single-Mutex `AfPtzCoordinator` + Preemptible Contrast-AF (`12` §6.3)
// ============================================================================

/// Default post-IR-cut settle delay before triggering a deferred AF re-focus pass.
pub const DEFAULT_IR_AF_SETTLE_DELAY: Duration = Duration::from_millis(1500);

/// Tuning parameters for host-driven coarse-to-fine contrast-AF sweeps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ContrastAfConfig {
    /// Coarse hill-climb step size in motor steps.
    pub coarse_step: u16,
    /// Fine refinement step size in motor steps (`<= coarse_step`).
    pub fine_step: u16,
    /// Optical + VA settle delay after each focus move.
    pub settle_delay: Duration,
    /// Hard cap on total probe moves per sweep.
    pub max_steps: u32,
    /// Stop coarse hill-climb after 2 consecutive drops exceeding this percentage below peak.
    pub drop_tolerance_pct: u8,
}

impl Default for ContrastAfConfig {
    fn default() -> Self {
        Self {
            coarse_step: 40,
            fine_step: 8,
            settle_delay: Duration::from_millis(60),
            max_steps: 64,
            drop_tolerance_pct: 15,
        }
    }
}

impl ContrastAfConfig {
    fn validate(&self) -> Result<()> {
        if self.coarse_step == 0 || self.fine_step == 0 {
            return Err(BoardError::InvalidArgument(
                "contrast-AF step sizes must be >= 1".to_owned(),
            ));
        }
        if self.fine_step > self.coarse_step {
            return Err(BoardError::InvalidArgument(format!(
                "contrast-AF fine_step ({}) exceeds coarse_step ({})",
                self.fine_step, self.coarse_step
            )));
        }
        if self.max_steps == 0 {
            return Err(BoardError::InvalidArgument(
                "contrast-AF max_steps must be >= 1".to_owned(),
            ));
        }
        if self.drop_tolerance_pct > 100 {
            return Err(BoardError::InvalidArgument(format!(
                "contrast-AF drop_tolerance_pct {} exceeds 100",
                self.drop_tolerance_pct
            )));
        }
        Ok(())
    }
}

/// Observable state of [`AfPtzCoordinator`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AfCoordinatorState {
    Idle,
    Sweeping,
    Converged { focus_pos: u16, score: u64 },
    Preempted,
}

/// Result of a [`AfPtzCoordinator::run_contrast_af`] sweep.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AfSweepOutcome {
    Converged {
        focus_pos: u16,
        best_score: u64,
        steps_taken: u32,
    },
    Preempted {
        last_best_pos: u16,
        steps_taken: u32,
    },
}

struct ActuatorInner<P, L> {
    ptz: Option<P>,
    lens: Option<L>,
    af_state: AfCoordinatorState,
    pending_ir_settle_until: Option<Instant>,
}

/// Single-mutex actuator coordinator serializing all Pan/Tilt, Zoom, Focus, and
/// host contrast-AF I/O with lock-free preemption (`12-ptz-af-lighting.md` §6.3).
///
/// Any manual PTZ, zoom, focus, or stop command increments the atomic generation
/// counter *before* acquiring the actuator mutex, immediately preempting an
/// in-flight contrast-AF sweep between steps with zero wire-I/O interleaving.
pub struct AfPtzCoordinator<P, L> {
    actuator: Mutex<ActuatorInner<P, L>>,
    generation: AtomicU64,
}

impl<P, L> AfPtzCoordinator<P, L> {
    pub fn new(ptz: Option<P>, lens: Option<L>) -> Self {
        Self {
            actuator: Mutex::new(ActuatorInner {
                ptz,
                lens,
                af_state: AfCoordinatorState::Idle,
                pending_ir_settle_until: None,
            }),
            generation: AtomicU64::new(0),
        }
    }

    /// Current preemption generation counter.
    pub fn generation(&self) -> u64 {
        self.generation.load(Ordering::SeqCst)
    }

    /// Current AF coordinator state.
    pub fn af_state(&self) -> AfCoordinatorState {
        self.actuator
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .af_state
    }

    /// Cancel any active contrast-AF sweep without moving actuators.
    pub fn cancel_af(&self) -> u64 {
        self.generation.fetch_add(1, Ordering::SeqCst) + 1
    }

    /// Notify the coordinator of a day <-> night IR-cut transition (`12` §6.3).
    ///
    /// Preempts any in-flight pre-transition AF sweep and arms a deferred settle
    /// deadline so callers can re-trigger AF after AE stabilizes.
    pub fn notify_day_night_transition(&self, now: Instant, settle_delay: Duration) {
        self.cancel_af();
        let mut inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        inner.pending_ir_settle_until = Some(now + settle_delay);
    }

    /// Returns `true` once when a deferred post-IR-cut AF settle deadline has elapsed.
    pub fn take_deferred_af_due(&self, now: Instant) -> bool {
        let mut inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(deadline) = inner.pending_ir_settle_until
            && now >= deadline
        {
            inner.pending_ir_settle_until = None;
            return true;
        }
        false
    }
}

impl<P: PanTiltDriver, L: LensMotor> AfPtzCoordinator<P, L> {
    pub fn ptz_capabilities(&self) -> Option<PtzCapabilities> {
        let inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        inner.ptz.as_ref().map(PanTiltDriver::capabilities)
    }

    pub fn ptz_position(&self) -> Result<Option<PtzPosition>> {
        let mut inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        match inner.ptz.as_mut() {
            Some(ptz) => ptz.position().map(Some),
            None => Ok(None),
        }
    }

    pub fn ptz_is_busy(&self) -> Result<Option<PtzBusy>> {
        let mut inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        match inner.ptz.as_mut() {
            Some(ptz) => ptz.is_busy().map(Some),
            None => Ok(None),
        }
    }

    /// Preempt any active AF sweep and move pan/tilt to absolute coordinates.
    pub fn ptz_move_to(&self, pan: u16, tilt: u16, speed: u8) -> Result<()> {
        self.cancel_af();
        let mut inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        let ptz = inner
            .ptz
            .as_mut()
            .ok_or_else(|| BoardError::InvalidArgument("PTZ driver not present".to_owned()))?;
        ptz.move_to(pan, tilt, speed)
    }

    /// Preempt any active AF sweep and start continuous pan/tilt movement.
    pub fn ptz_move_continuous(&self, pan_dir: PanDir, tilt_dir: TiltDir, speed: u8) -> Result<()> {
        self.cancel_af();
        let mut inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        let ptz = inner
            .ptz
            .as_mut()
            .ok_or_else(|| BoardError::InvalidArgument("PTZ driver not present".to_owned()))?;
        ptz.move_continuous(pan_dir, tilt_dir, speed)
    }

    /// Preempt any active AF sweep and stop PTZ and lens actuators.
    pub fn stop_all(&self) -> Result<()> {
        self.cancel_af();
        let mut inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        let mut first_err: Option<BoardError> = None;
        if let Some(ptz) = inner.ptz.as_mut()
            && let Err(e) = ptz.stop()
        {
            first_err = Some(e);
        }
        if let Some(lens) = inner.lens.as_ref() {
            if let Err(e) = lens.stop_zoom()
                && first_err.is_none()
            {
                first_err = Some(e);
            }
            if let Err(e) = lens.stop_focus()
                && first_err.is_none()
            {
                first_err = Some(e);
            }
        }
        match first_err {
            Some(e) => Err(e),
            None => Ok(()),
        }
    }

    /// Preempt any active AF sweep and move pan/tilt to home position.
    pub fn ptz_home(&self) -> Result<()> {
        self.cancel_af();
        let mut inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        let ptz = inner
            .ptz
            .as_mut()
            .ok_or_else(|| BoardError::InvalidArgument("PTZ driver not present".to_owned()))?;
        ptz.home()
    }

    pub fn zoom_pos(&self) -> Result<Option<u16>> {
        let inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        match inner.lens.as_ref() {
            Some(lens) => lens.zoom_pos().map(Some),
            None => Ok(None),
        }
    }

    /// Preempt any active AF sweep and move optical zoom to `target_pos`.
    pub fn zoom_to(&self, target_pos: u16) -> Result<()> {
        self.cancel_af();
        let inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        let lens = inner
            .lens
            .as_ref()
            .ok_or_else(|| BoardError::InvalidArgument("lens motor not present".to_owned()))?;
        lens.zoom_to(target_pos)
    }

    /// Preempt any active AF sweep and step optical zoom by `delta`.
    pub fn zoom_step(&self, delta: i32) -> Result<u16> {
        self.cancel_af();
        let inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        let lens = inner
            .lens
            .as_ref()
            .ok_or_else(|| BoardError::InvalidArgument("lens motor not present".to_owned()))?;
        lens.zoom_step(delta)
    }

    pub fn focus_pos(&self) -> Result<Option<u16>> {
        let inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        match inner.lens.as_ref() {
            Some(lens) => lens.focus_pos().map(Some),
            None => Ok(None),
        }
    }

    pub fn focus_range(&self) -> Result<Option<LensRange>> {
        let inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        match inner.lens.as_ref() {
            Some(lens) => lens.focus_range().map(Some),
            None => Ok(None),
        }
    }

    pub fn af_status(&self) -> Result<Option<AfExecStatus>> {
        let inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        match inner.lens.as_ref() {
            Some(lens) => lens.af_status().map(Some),
            None => Ok(None),
        }
    }

    /// Preempt any active AF sweep and move focus to `target_pos`.
    pub fn focus_to(&self, target_pos: u16) -> Result<()> {
        self.cancel_af();
        let inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        let lens = inner
            .lens
            .as_ref()
            .ok_or_else(|| BoardError::InvalidArgument("lens motor not present".to_owned()))?;
        lens.focus_to(target_pos)
    }

    /// Preempt any active AF sweep and step focus by `delta`.
    pub fn focus_step(&self, delta: i32) -> Result<u16> {
        self.cancel_af();
        let inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        let lens = inner
            .lens
            .as_ref()
            .ok_or_else(|| BoardError::InvalidArgument("lens motor not present".to_owned()))?;
        lens.focus_step(delta)
    }

    /// Trigger vendor `nvt_af.ko` hardware AF sweep (`AFT_ITEM_RETRIGGER`).
    pub fn trigger_hardware_af(&self) -> Result<()> {
        self.cancel_af();
        let inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
        let lens = inner
            .lens
            .as_ref()
            .ok_or_else(|| BoardError::InvalidArgument("lens motor not present".to_owned()))?;
        lens.trigger_autofocus()
    }

    /// Run a preemptible 2-stage coarse-to-fine contrast-AF sweep over [`LensMotor`]
    /// and a [`FocusScoreSource`] (such as [`NvtIspVaStats`]).
    ///
    /// Releases the actuator mutex during optical settling and VA reads so manual
    /// PTZ/zoom/focus commands preempt the sweep immediately without blocking.
    pub fn run_contrast_af<S: FocusScoreSource>(
        &self,
        score_src: &S,
        cfg: &ContrastAfConfig,
    ) -> Result<AfSweepOutcome> {
        cfg.validate()?;
        let my_gen = self.generation.fetch_add(1, Ordering::SeqCst) + 1;

        let (range, start_pos) = {
            let mut inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
            let lens = inner
                .lens
                .as_ref()
                .ok_or_else(|| BoardError::InvalidArgument("lens motor not present".to_owned()))?;
            let range = lens.focus_range()?;
            let pos = lens.focus_pos()?.clamp(range.min, range.max);
            inner.af_state = AfCoordinatorState::Sweeping;
            (range, pos)
        };

        let mut steps_taken: u32 = 0;
        let mut best_pos = start_pos;
        let mut best_score: u64 = 0;

        let probe = |pos: u16,
                     best_pos: &mut u16,
                     best_score: &mut u64,
                     steps_taken: &mut u32|
         -> Result<Option<u64>> {
            if self.generation.load(Ordering::SeqCst) != my_gen {
                return Ok(None);
            }
            {
                let inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
                if self.generation.load(Ordering::SeqCst) != my_gen {
                    return Ok(None);
                }
                if let Some(lens) = inner.lens.as_ref() {
                    lens.focus_to(pos)?;
                }
            }
            *steps_taken += 1;
            if !cfg.settle_delay.is_zero() {
                std::thread::sleep(cfg.settle_delay);
            }
            if self.generation.load(Ordering::SeqCst) != my_gen {
                return Ok(None);
            }
            let score = score_src.measure_score()?;
            if self.generation.load(Ordering::SeqCst) != my_gen {
                return Ok(None);
            }
            if score >= *best_score {
                *best_score = score;
                *best_pos = pos;
            }
            Ok(Some(score))
        };

        macro_rules! check_probe {
            ($res:expr) => {
                match $res? {
                    Some(v) => v,
                    None => {
                        let mut inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
                        if inner.af_state == AfCoordinatorState::Sweeping {
                            inner.af_state = AfCoordinatorState::Preempted;
                        }
                        return Ok(AfSweepOutcome::Preempted {
                            last_best_pos: best_pos,
                            steps_taken,
                        });
                    }
                }
            };
        }

        // Stage 1: Determine uphill coarse direction around `start_pos`
        let s0 = check_probe!(probe(
            start_pos,
            &mut best_pos,
            &mut best_score,
            &mut steps_taken
        ));

        let pos_plus = start_pos.saturating_add(cfg.coarse_step).min(range.max);
        let pos_minus = start_pos.saturating_sub(cfg.coarse_step).max(range.min);

        let s_plus = if pos_plus != start_pos && steps_taken < cfg.max_steps {
            Some(check_probe!(probe(
                pos_plus,
                &mut best_pos,
                &mut best_score,
                &mut steps_taken
            )))
        } else {
            None
        };
        let s_minus = if pos_minus != start_pos && steps_taken < cfg.max_steps {
            Some(check_probe!(probe(
                pos_minus,
                &mut best_pos,
                &mut best_score,
                &mut steps_taken
            )))
        } else {
            None
        };

        let dir: i32 = match (s_plus, s_minus) {
            (Some(sp), Some(sm)) if sp > s0 && sp >= sm => 1,
            (Some(_), Some(sm)) if sm > s0 => -1,
            (Some(sp), None) if sp > s0 => 1,
            (None, Some(sm)) if sm > s0 => -1,
            _ => 0,
        };

        // Coarse hill-climb along winning direction
        if dir != 0 {
            let mut cur = if dir > 0 { pos_plus } else { pos_minus };
            let mut consecutive_drops: u32 = 0;
            while steps_taken < cfg.max_steps {
                let next = if dir > 0 {
                    cur.saturating_add(cfg.coarse_step).min(range.max)
                } else {
                    cur.saturating_sub(cfg.coarse_step).max(range.min)
                };
                if next == cur {
                    break;
                }
                cur = next;
                let score =
                    check_probe!(probe(cur, &mut best_pos, &mut best_score, &mut steps_taken));
                let drop_floor =
                    best_score.saturating_mul(u64::from(100 - cfg.drop_tolerance_pct)) / 100;
                if score < drop_floor {
                    consecutive_drops += 1;
                    if consecutive_drops >= 2 {
                        break;
                    }
                } else {
                    consecutive_drops = 0;
                }
            }
        }

        // Stage 2: Fine bracket sweep around coarse peak `best_pos`
        let fine_lo = best_pos.saturating_sub(cfg.coarse_step).max(range.min);
        let fine_hi = best_pos.saturating_add(cfg.coarse_step).min(range.max);
        let mut p = fine_lo;
        while p <= fine_hi && steps_taken < cfg.max_steps {
            let _ = check_probe!(probe(p, &mut best_pos, &mut best_score, &mut steps_taken));
            match p.checked_add(cfg.fine_step) {
                Some(next) if next > p => p = next,
                _ => break,
            }
        }

        // Park lens at best sharpness position (unless preempted)
        {
            let mut inner = self.actuator.lock().unwrap_or_else(|e| e.into_inner());
            if self.generation.load(Ordering::SeqCst) != my_gen {
                if inner.af_state == AfCoordinatorState::Sweeping {
                    inner.af_state = AfCoordinatorState::Preempted;
                }
                return Ok(AfSweepOutcome::Preempted {
                    last_best_pos: best_pos,
                    steps_taken,
                });
            }
            if let Some(lens) = inner.lens.as_ref() {
                lens.focus_to(best_pos)?;
            }
            inner.af_state = AfCoordinatorState::Converged {
                focus_pos: best_pos,
                score: best_score,
            };
        }

        Ok(AfSweepOutcome::Converged {
            focus_pos: best_pos,
            best_score,
            steps_taken,
        })
    }
}

// ============================================================================
// High-Level Lens / AF Trait & Types
// ============================================================================

/// Autofocus sweep execution state (`AFT_ITEM_EXEC_STATUS`, `12` §4.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AfExecStatus {
    /// `0`: AF sweep running or idle.
    RunningOrIdle,
    /// `1`: AF converged / done.
    Converged,
    /// `0x20`: Exceeded `max_count` iterations.
    MaxCountExceeded,
    /// Any other raw status code.
    Unknown(u32),
}

impl AfExecStatus {
    pub const fn from_raw(raw: u32) -> Self {
        match raw {
            0 => Self::RunningOrIdle,
            1 => Self::Converged,
            0x20 => Self::MaxCountExceeded,
            other => Self::Unknown(other),
        }
    }
}

/// Valid step range for an optical axis.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LensRange {
    pub min: u16,
    pub max: u16,
}

/// Lens driver capabilities (`ISPT_ITEM_MOTOR_MISC` GET `2`, `12` §4.2C).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LensCapabilities {
    pub has_focus: bool,
    pub has_zoom: bool,
    pub has_iris: bool,
    pub has_ircut: bool,
}

impl LensCapabilities {
    pub const fn from_mask(mask: u32) -> Self {
        Self {
            has_focus: (mask & 0x01) != 0,
            has_zoom: (mask & 0x02) != 0,
            has_iris: (mask & 0x04) != 0,
            has_ircut: (mask & 0x08) != 0,
        }
    }
}

/// Hardware-agnostic motorized optical zoom & autofocus trait (`12-ptz-af-lighting.md` §6.2).
pub trait LensMotor {
    fn zoom_pos(&self) -> Result<u16>;
    fn zoom_to(&self, target_pos: u16) -> Result<()>;
    fn zoom_step(&self, delta: i32) -> Result<u16>;
    fn stop_zoom(&self) -> Result<()>;
    fn focus_pos(&self) -> Result<u16>;
    fn focus_range(&self) -> Result<LensRange>;
    fn focus_to(&self, target_pos: u16) -> Result<()>;
    fn focus_step(&self, delta: i32) -> Result<u16>;
    fn stop_focus(&self) -> Result<()>;
    fn is_zoom_busy(&self) -> Result<bool>;
    fn is_focus_busy(&self) -> Result<bool>;
    fn trigger_autofocus(&self) -> Result<()>;
    fn af_status(&self) -> Result<AfExecStatus>;
}

impl<T: LensMotor + ?Sized> LensMotor for Box<T> {
    fn zoom_pos(&self) -> Result<u16> {
        (**self).zoom_pos()
    }
    fn zoom_to(&self, target_pos: u16) -> Result<()> {
        (**self).zoom_to(target_pos)
    }
    fn zoom_step(&self, delta: i32) -> Result<u16> {
        (**self).zoom_step(delta)
    }
    fn stop_zoom(&self) -> Result<()> {
        (**self).stop_zoom()
    }
    fn focus_pos(&self) -> Result<u16> {
        (**self).focus_pos()
    }
    fn focus_range(&self) -> Result<LensRange> {
        (**self).focus_range()
    }
    fn focus_to(&self, target_pos: u16) -> Result<()> {
        (**self).focus_to(target_pos)
    }
    fn focus_step(&self, delta: i32) -> Result<u16> {
        (**self).focus_step(delta)
    }
    fn stop_focus(&self) -> Result<()> {
        (**self).stop_focus()
    }
    fn is_zoom_busy(&self) -> Result<bool> {
        (**self).is_zoom_busy()
    }
    fn is_focus_busy(&self) -> Result<bool> {
        (**self).is_focus_busy()
    }
    fn trigger_autofocus(&self) -> Result<()> {
        (**self).trigger_autofocus()
    }
    fn af_status(&self) -> Result<AfExecStatus> {
        (**self).af_status()
    }
}

impl<T: LensMotor + ?Sized> LensMotor for Arc<T> {
    fn zoom_pos(&self) -> Result<u16> {
        (**self).zoom_pos()
    }
    fn zoom_to(&self, target_pos: u16) -> Result<()> {
        (**self).zoom_to(target_pos)
    }
    fn zoom_step(&self, delta: i32) -> Result<u16> {
        (**self).zoom_step(delta)
    }
    fn stop_zoom(&self) -> Result<()> {
        (**self).stop_zoom()
    }
    fn focus_pos(&self) -> Result<u16> {
        (**self).focus_pos()
    }
    fn focus_range(&self) -> Result<LensRange> {
        (**self).focus_range()
    }
    fn focus_to(&self, target_pos: u16) -> Result<()> {
        (**self).focus_to(target_pos)
    }
    fn focus_step(&self, delta: i32) -> Result<u16> {
        (**self).focus_step(delta)
    }
    fn stop_focus(&self) -> Result<()> {
        (**self).stop_focus()
    }
    fn is_zoom_busy(&self) -> Result<bool> {
        (**self).is_zoom_busy()
    }
    fn is_focus_busy(&self) -> Result<bool> {
        (**self).is_focus_busy()
    }
    fn trigger_autofocus(&self) -> Result<()> {
        (**self).trigger_autofocus()
    }
    fn af_status(&self) -> Result<AfExecStatus> {
        (**self).af_status()
    }
}

/// Low-level `/dev/nvt_isp` motor/AF ioctl transport (real [`IspDevice`] or host test double).
pub trait MotorIoctl {
    fn motor_cmd_get(&self, cmd: u32, payload: &mut IsptMotorCmd) -> Result<()>;
    fn motor_cmd_set(&self, cmd: u32, payload: &IsptMotorCmd) -> Result<()>;
    fn motor_misc_get(&self, payload: &mut IsptMotorMiscCmd) -> Result<()>;
    fn motor_misc_set(&self, payload: &IsptMotorMiscCmd) -> Result<()>;
    fn af_u32_get(&self, cmd: u32, payload: &mut IspU32Param) -> Result<()>;
    fn af_u32_set(&self, cmd: u32, payload: &IspU32Param) -> Result<()>;
    fn af_step_size_get(&self, payload: &mut AftStepSize) -> Result<()>;
    fn af_step_size_set(&self, payload: &AftStepSize) -> Result<()>;
    fn af_exec_status_get(&self, payload: &mut AftExecStatus) -> Result<()>;
    fn va_data_get(&self, payload: &mut IsptVaData) -> Result<()>;
}

impl MotorIoctl for IspDevice {
    fn motor_cmd_get(&self, cmd: u32, payload: &mut IsptMotorCmd) -> Result<()> {
        self.ioctl_raw(cmd, (payload as *mut IsptMotorCmd).cast())
    }

    fn motor_cmd_set(&self, cmd: u32, payload: &IsptMotorCmd) -> Result<()> {
        // NOTE: `nvt_isp.ko` never calls `copy_to_user` on SET (`0x4004xxxx`).
        // Copy to a local scratch struct so callers can never observe stale SET output fields.
        let mut scratch = *payload;
        self.ioctl_raw(cmd, (&raw mut scratch).cast())
    }

    fn motor_misc_get(&self, payload: &mut IsptMotorMiscCmd) -> Result<()> {
        self.ioctl_raw(
            ISPT_ITEM_MOTOR_MISC_GET,
            (payload as *mut IsptMotorMiscCmd).cast(),
        )
    }

    fn motor_misc_set(&self, payload: &IsptMotorMiscCmd) -> Result<()> {
        let mut scratch = *payload;
        self.ioctl_raw(ISPT_ITEM_MOTOR_MISC_SET, (&raw mut scratch).cast())
    }

    fn af_u32_get(&self, cmd: u32, payload: &mut IspU32Param) -> Result<()> {
        self.ioctl_raw(cmd, (payload as *mut IspU32Param).cast())
    }

    fn af_u32_set(&self, cmd: u32, payload: &IspU32Param) -> Result<()> {
        let mut scratch = *payload;
        self.ioctl_raw(cmd, (&raw mut scratch).cast())
    }

    fn af_step_size_get(&self, payload: &mut AftStepSize) -> Result<()> {
        self.ioctl_raw(AFT_ITEM_STEP_SIZE_GET, (payload as *mut AftStepSize).cast())
    }

    fn af_step_size_set(&self, payload: &AftStepSize) -> Result<()> {
        let mut scratch = *payload;
        self.ioctl_raw(AFT_ITEM_STEP_SIZE_SET, (&raw mut scratch).cast())
    }

    fn af_exec_status_get(&self, payload: &mut AftExecStatus) -> Result<()> {
        self.ioctl_raw(
            AFT_ITEM_EXEC_STATUS_GET,
            (payload as *mut AftExecStatus).cast(),
        )
    }

    fn va_data_get(&self, payload: &mut IsptVaData) -> Result<()> {
        self.ioctl_raw(ISPT_ITEM_VA_DATA_GET, (payload as *mut IsptVaData).cast())
    }
}

impl<T: MotorIoctl + ?Sized> MotorIoctl for &T {
    fn motor_cmd_get(&self, cmd: u32, payload: &mut IsptMotorCmd) -> Result<()> {
        (**self).motor_cmd_get(cmd, payload)
    }
    fn motor_cmd_set(&self, cmd: u32, payload: &IsptMotorCmd) -> Result<()> {
        (**self).motor_cmd_set(cmd, payload)
    }
    fn motor_misc_get(&self, payload: &mut IsptMotorMiscCmd) -> Result<()> {
        (**self).motor_misc_get(payload)
    }
    fn motor_misc_set(&self, payload: &IsptMotorMiscCmd) -> Result<()> {
        (**self).motor_misc_set(payload)
    }
    fn af_u32_get(&self, cmd: u32, payload: &mut IspU32Param) -> Result<()> {
        (**self).af_u32_get(cmd, payload)
    }
    fn af_u32_set(&self, cmd: u32, payload: &IspU32Param) -> Result<()> {
        (**self).af_u32_set(cmd, payload)
    }
    fn af_step_size_get(&self, payload: &mut AftStepSize) -> Result<()> {
        (**self).af_step_size_get(payload)
    }
    fn af_step_size_set(&self, payload: &AftStepSize) -> Result<()> {
        (**self).af_step_size_set(payload)
    }
    fn af_exec_status_get(&self, payload: &mut AftExecStatus) -> Result<()> {
        (**self).af_exec_status_get(payload)
    }
    fn va_data_get(&self, payload: &mut IsptVaData) -> Result<()> {
        (**self).va_data_get(payload)
    }
}

/// `/dev/nvt_isp` motorized lens & autofocus controller (`nvt_af.ko` + `nvt_mtr_an41908.ko`).
#[derive(Debug)]
pub struct NvtIspMotor<T> {
    dev: T,
    isp_id: u32,
}

impl<T: MotorIoctl> NvtIspMotor<T> {
    /// Wrap an [`IspDevice`] (or `&IspDevice` / test double) for ISP channel `isp_id` (`0`).
    pub fn new(dev: T, isp_id: u32) -> Self {
        Self { dev, isp_id }
    }

    pub fn driver_name(&self) -> Result<String> {
        let mut cmd = IsptMotorMiscCmd {
            cmd_type: MOTOR_MISC_GET_DRIVER_NAME,
            ..IsptMotorMiscCmd::default()
        };
        self.dev.motor_misc_get(&mut cmd)?;
        let mut bytes = Vec::with_capacity(64);
        for word in cmd.data {
            bytes.extend_from_slice(&word.to_ne_bytes());
        }
        let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
        Ok(String::from_utf8_lossy(&bytes[..end]).into_owned())
    }

    pub fn capabilities(&self) -> Result<LensCapabilities> {
        let mut cmd = IsptMotorMiscCmd {
            cmd_type: MOTOR_MISC_GET_CAPABILITY,
            ..IsptMotorMiscCmd::default()
        };
        self.dev.motor_misc_get(&mut cmd)?;
        Ok(LensCapabilities::from_mask(cmd.data[0]))
    }

    /// Home/initialize focus motor (async, `12` §4.2A).
    pub fn init_focus(&self) -> Result<()> {
        let cmd = IsptMotorCmd {
            cmd_type: MOTOR_FOCUS_SET_INIT,
            ..IsptMotorCmd::default()
        };
        self.dev.motor_cmd_set(ISPT_ITEM_MOTOR_FOCUS_SET, &cmd)
    }

    /// Home/initialize zoom motor (async, `12` §4.2B).
    pub fn init_zoom(&self) -> Result<()> {
        let cmd = IsptMotorCmd {
            cmd_type: MOTOR_ZOOM_SET_INIT,
            ..IsptMotorCmd::default()
        };
        self.dev.motor_cmd_set(ISPT_ITEM_MOTOR_ZOOM_SET, &cmd)
    }

    /// Move focus synchronously to `target_pos` (`cmd_type = 5`, blocking, `12` §4.2A).
    pub fn set_focus_sync(&self, target_pos: u16) -> Result<()> {
        let cmd = IsptMotorCmd {
            cmd_type: MOTOR_FOCUS_SET_POS_SYNC,
            arg: [u32::from(target_pos), 0],
            data: [0; 2],
        };
        self.dev.motor_cmd_set(ISPT_ITEM_MOTOR_FOCUS_SET, &cmd)
    }

    /// Move focus asynchronously to `target_pos` (`cmd_type = 6`, `12` §4.2A).
    pub fn set_focus_async(&self, target_pos: u16) -> Result<()> {
        let cmd = IsptMotorCmd {
            cmd_type: MOTOR_FOCUS_SET_POS_ASYNC,
            arg: [u32::from(target_pos), 0],
            data: [0; 2],
        };
        self.dev.motor_cmd_set(ISPT_ITEM_MOTOR_FOCUS_SET, &cmd)
    }

    /// Enable or disable `nvt_af.ko` (`AFT_ITEM_ENABLE`, `12` §4.3).
    pub fn set_af_enabled(&self, enable: bool) -> Result<()> {
        let param = IspU32Param {
            id: self.isp_id,
            val: u32::from(enable),
        };
        self.dev.af_u32_set(AFT_ITEM_ENABLE_SET, &param)
    }

    /// Configure 3-stage AF search step sizes (`AFT_ITEM_STEP_SIZE`, `12` §4.3).
    pub fn set_af_step_size(&self, rough: u32, fine: u32, final_step: u32) -> Result<()> {
        let param = AftStepSize {
            id: self.isp_id,
            rough,
            fine,
            final_step,
        };
        self.dev.af_step_size_set(&param)
    }

    /// Configure AF sensor resolution preset (`0..=11`, `AFT_ITEM_SEN_RESOLUTION`, `12` §4.3).
    pub fn set_af_sen_resolution(&self, resolution: u32) -> Result<()> {
        if resolution > 11 {
            return Err(BoardError::InvalidArgument(format!(
                "AF sensor resolution preset {resolution} exceeds 11"
            )));
        }
        let param = IspU32Param {
            id: self.isp_id,
            val: resolution,
        };
        self.dev.af_u32_set(AFT_ITEM_SEN_RESOLUTION_SET, &param)
    }

    /// Read raw 8x8 hardware VA contrast grid (`ISPT_ITEM_VA_DATA`, `12` §4.3).
    pub fn read_va_grid(&self) -> Result<[u32; 64]> {
        let mut va = IsptVaData::zeroed(self.isp_id);
        self.dev.va_data_get(&mut va)?;
        Ok(va.sharpness_grid())
    }

    /// Switch the AN41908/MS41929 integrated IR-cut solenoid (`ISPT_ITEM_MOTOR_MISC` SET `5`, `12` §4.2C).
    pub fn set_ircut(&self, night: bool, pulse_ms: u32) -> Result<()> {
        if pulse_ms > MOTOR_IRCUT_MAX_PULSE_MS {
            return Err(BoardError::InvalidArgument(format!(
                "AN41908 IR-cut pulse {pulse_ms} ms exceeds max {MOTOR_IRCUT_MAX_PULSE_MS} ms"
            )));
        }
        let mut cmd = IsptMotorMiscCmd {
            cmd_type: MOTOR_MISC_SET_IRCUT,
            ..IsptMotorMiscCmd::default()
        };
        cmd.arg[0] = u32::from(night);
        cmd.arg[1] = pulse_ms;
        self.dev.motor_misc_set(&cmd)
    }
}

impl<T: MotorIoctl> LensMotor for NvtIspMotor<T> {
    fn zoom_pos(&self) -> Result<u16> {
        let mut cmd = IsptMotorCmd {
            cmd_type: MOTOR_ZOOM_GET_POS,
            ..IsptMotorCmd::default()
        };
        self.dev.motor_cmd_get(ISPT_ITEM_MOTOR_ZOOM_GET, &mut cmd)?;
        Ok((cmd.data[0] & 0xFFFF) as u16)
    }

    fn zoom_to(&self, target_pos: u16) -> Result<()> {
        let cmd = IsptMotorCmd {
            cmd_type: MOTOR_ZOOM_SET_POS,
            arg: [u32::from(target_pos), 0],
            data: [0; 2],
        };
        self.dev.motor_cmd_set(ISPT_ITEM_MOTOR_ZOOM_SET, &cmd)
    }

    fn zoom_step(&self, delta: i32) -> Result<u16> {
        let cur = i32::from(self.zoom_pos()?);
        let target = cur.saturating_add(delta).clamp(0, i32::from(u16::MAX)) as u16;
        self.zoom_to(target)?;
        Ok(target)
    }

    fn stop_zoom(&self) -> Result<()> {
        let cmd = IsptMotorCmd {
            cmd_type: MOTOR_ZOOM_SET_STOP,
            ..IsptMotorCmd::default()
        };
        self.dev.motor_cmd_set(ISPT_ITEM_MOTOR_ZOOM_SET, &cmd)
    }

    fn focus_pos(&self) -> Result<u16> {
        let mut cmd = IsptMotorCmd {
            cmd_type: MOTOR_FOCUS_GET_POS,
            ..IsptMotorCmd::default()
        };
        self.dev
            .motor_cmd_get(ISPT_ITEM_MOTOR_FOCUS_GET, &mut cmd)?;
        Ok((cmd.data[0] & 0xFFFF) as u16)
    }

    fn focus_range(&self) -> Result<LensRange> {
        let mut cmd = IsptMotorCmd {
            cmd_type: MOTOR_FOCUS_GET_RANGE,
            ..IsptMotorCmd::default()
        };
        self.dev
            .motor_cmd_get(ISPT_ITEM_MOTOR_FOCUS_GET, &mut cmd)?;
        Ok(LensRange {
            min: (cmd.data[0] & 0xFFFF) as u16,
            max: (cmd.data[1] & 0xFFFF) as u16,
        })
    }

    fn focus_to(&self, target_pos: u16) -> Result<()> {
        self.set_focus_async(target_pos)
    }

    fn focus_step(&self, delta: i32) -> Result<u16> {
        let cur = i32::from(self.focus_pos()?);
        let range = self.focus_range()?;
        let target = cur
            .saturating_add(delta)
            .clamp(i32::from(range.min), i32::from(range.max)) as u16;
        self.focus_to(target)?;
        Ok(target)
    }

    fn stop_focus(&self) -> Result<()> {
        let cmd = IsptMotorCmd {
            cmd_type: MOTOR_FOCUS_SET_STOP,
            ..IsptMotorCmd::default()
        };
        self.dev.motor_cmd_set(ISPT_ITEM_MOTOR_FOCUS_SET, &cmd)
    }

    fn is_zoom_busy(&self) -> Result<bool> {
        let mut cmd = IsptMotorCmd {
            cmd_type: MOTOR_ZOOM_GET_BUSY,
            ..IsptMotorCmd::default()
        };
        self.dev.motor_cmd_get(ISPT_ITEM_MOTOR_ZOOM_GET, &mut cmd)?;
        Ok(cmd.data[0] != 0)
    }

    fn is_focus_busy(&self) -> Result<bool> {
        let mut cmd = IsptMotorCmd {
            cmd_type: MOTOR_FOCUS_GET_BUSY,
            ..IsptMotorCmd::default()
        };
        self.dev
            .motor_cmd_get(ISPT_ITEM_MOTOR_FOCUS_GET, &mut cmd)?;
        Ok(cmd.data[0] != 0)
    }

    fn trigger_autofocus(&self) -> Result<()> {
        let param = IspU32Param {
            id: self.isp_id,
            val: 1,
        };
        self.dev.af_u32_set(AFT_ITEM_RETRIGGER_SET, &param)
    }

    fn af_status(&self) -> Result<AfExecStatus> {
        let mut st = AftExecStatus {
            id: self.isp_id,
            ..AftExecStatus::default()
        };
        self.dev.af_exec_status_get(&mut st)?;
        Ok(AfExecStatus::from_raw(st.status))
    }
}

// ============================================================================
// MockLensMotor (Host tests & `--dry-run-mock`)
// ============================================================================

#[derive(Debug)]
struct MockLensState {
    zoom_pos: u16,
    zoom_max: u16,
    focus_pos: u16,
    focus_range: LensRange,
    af_status: AfExecStatus,
    af_triggers: u32,
}

/// Thread-safe mock implementing [`LensMotor`].
#[derive(Debug)]
pub struct MockLensMotor {
    state: Mutex<MockLensState>,
}

impl Default for MockLensMotor {
    fn default() -> Self {
        Self::new(1171, LensRange { min: 0, max: 3020 })
    }
}

impl MockLensMotor {
    pub fn new(zoom_max: u16, focus_range: LensRange) -> Self {
        Self {
            state: Mutex::new(MockLensState {
                zoom_pos: 0,
                zoom_max,
                focus_pos: focus_range.min,
                focus_range,
                af_status: AfExecStatus::Converged,
                af_triggers: 0,
            }),
        }
    }

    pub fn af_trigger_count(&self) -> u32 {
        self.state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .af_triggers
    }
}

impl LensMotor for MockLensMotor {
    fn zoom_pos(&self) -> Result<u16> {
        Ok(self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .zoom_pos)
    }

    fn zoom_to(&self, target_pos: u16) -> Result<()> {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.zoom_pos = target_pos.min(st.zoom_max);
        Ok(())
    }

    fn zoom_step(&self, delta: i32) -> Result<u16> {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let target = i32::from(st.zoom_pos)
            .saturating_add(delta)
            .clamp(0, i32::from(st.zoom_max)) as u16;
        st.zoom_pos = target;
        Ok(target)
    }

    fn stop_zoom(&self) -> Result<()> {
        Ok(())
    }

    fn focus_pos(&self) -> Result<u16> {
        Ok(self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .focus_pos)
    }

    fn focus_range(&self) -> Result<LensRange> {
        Ok(self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .focus_range)
    }

    fn focus_to(&self, target_pos: u16) -> Result<()> {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.focus_pos = target_pos.clamp(st.focus_range.min, st.focus_range.max);
        Ok(())
    }

    fn focus_step(&self, delta: i32) -> Result<u16> {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let target = i32::from(st.focus_pos)
            .saturating_add(delta)
            .clamp(i32::from(st.focus_range.min), i32::from(st.focus_range.max))
            as u16;
        st.focus_pos = target;
        Ok(target)
    }

    fn stop_focus(&self) -> Result<()> {
        Ok(())
    }

    fn is_zoom_busy(&self) -> Result<bool> {
        Ok(false)
    }

    fn is_focus_busy(&self) -> Result<bool> {
        Ok(false)
    }

    fn trigger_autofocus(&self) -> Result<()> {
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.af_triggers += 1;
        st.af_status = AfExecStatus::Converged;
        Ok(())
    }

    fn af_status(&self) -> Result<AfExecStatus> {
        Ok(self
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .af_status)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct MockMotorIoctl {
        zoom_pos: Mutex<u16>,
        focus_pos: Mutex<u16>,
        af_status: Mutex<u32>,
        calls: Mutex<Vec<(u32, u32)>>,
    }

    impl MockMotorIoctl {
        fn new() -> Self {
            Self {
                zoom_pos: Mutex::new(100),
                focus_pos: Mutex::new(500),
                af_status: Mutex::new(1),
                calls: Mutex::new(Vec::new()),
            }
        }
    }

    impl MotorIoctl for MockMotorIoctl {
        fn motor_cmd_get(&self, cmd: u32, payload: &mut IsptMotorCmd) -> Result<()> {
            self.calls.lock().unwrap().push((cmd, payload.cmd_type));
            match (cmd, payload.cmd_type) {
                (ISPT_ITEM_MOTOR_ZOOM_GET, MOTOR_ZOOM_GET_POS) => {
                    payload.data[0] = u32::from(*self.zoom_pos.lock().unwrap()) | (1 << 16);
                }
                (ISPT_ITEM_MOTOR_ZOOM_GET, MOTOR_ZOOM_GET_BUSY) => {
                    payload.data[0] = 0;
                }
                (ISPT_ITEM_MOTOR_FOCUS_GET, MOTOR_FOCUS_GET_POS) => {
                    payload.data[0] = u32::from(*self.focus_pos.lock().unwrap()) | (1 << 16);
                }
                (ISPT_ITEM_MOTOR_FOCUS_GET, MOTOR_FOCUS_GET_RANGE) => {
                    payload.data[0] = 50;
                    payload.data[1] = 2000;
                }
                (ISPT_ITEM_MOTOR_FOCUS_GET, MOTOR_FOCUS_GET_BUSY) => {
                    payload.data[0] = 1;
                }
                _ => {}
            }
            Ok(())
        }

        fn motor_cmd_set(&self, cmd: u32, payload: &IsptMotorCmd) -> Result<()> {
            self.calls.lock().unwrap().push((cmd, payload.cmd_type));
            match (cmd, payload.cmd_type) {
                (ISPT_ITEM_MOTOR_ZOOM_SET, MOTOR_ZOOM_SET_POS) => {
                    *self.zoom_pos.lock().unwrap() = payload.arg[0] as u16;
                }
                (
                    ISPT_ITEM_MOTOR_FOCUS_SET,
                    MOTOR_FOCUS_SET_POS_ASYNC | MOTOR_FOCUS_SET_POS_SYNC,
                ) => {
                    *self.focus_pos.lock().unwrap() = payload.arg[0] as u16;
                }
                _ => {}
            }
            Ok(())
        }

        fn motor_misc_get(&self, payload: &mut IsptMotorMiscCmd) -> Result<()> {
            self.calls
                .lock()
                .unwrap()
                .push((ISPT_ITEM_MOTOR_MISC_GET, payload.cmd_type));
            match payload.cmd_type {
                MOTOR_MISC_GET_DRIVER_NAME => {
                    let name = b"RELMON-MS41929\0\0";
                    for (i, &chunk) in name.as_chunks::<4>().0.iter().enumerate() {
                        payload.data[i] = u32::from_ne_bytes(chunk);
                    }
                }
                MOTOR_MISC_GET_CAPABILITY => {
                    payload.data[0] = 0x0f;
                }
                _ => {}
            }
            Ok(())
        }

        fn motor_misc_set(&self, payload: &IsptMotorMiscCmd) -> Result<()> {
            self.calls
                .lock()
                .unwrap()
                .push((ISPT_ITEM_MOTOR_MISC_SET, payload.cmd_type));
            Ok(())
        }

        fn af_u32_get(&self, cmd: u32, payload: &mut IspU32Param) -> Result<()> {
            self.calls.lock().unwrap().push((cmd, payload.id));
            Ok(())
        }

        fn af_u32_set(&self, cmd: u32, payload: &IspU32Param) -> Result<()> {
            self.calls.lock().unwrap().push((cmd, payload.val));
            if cmd == AFT_ITEM_RETRIGGER_SET && payload.val == 1 {
                *self.af_status.lock().unwrap() = 0;
            }
            Ok(())
        }

        fn af_step_size_get(&self, payload: &mut AftStepSize) -> Result<()> {
            self.calls
                .lock()
                .unwrap()
                .push((AFT_ITEM_STEP_SIZE_GET, payload.id));
            Ok(())
        }

        fn af_step_size_set(&self, payload: &AftStepSize) -> Result<()> {
            self.calls
                .lock()
                .unwrap()
                .push((AFT_ITEM_STEP_SIZE_SET, payload.rough));
            Ok(())
        }

        fn af_exec_status_get(&self, payload: &mut AftExecStatus) -> Result<()> {
            self.calls
                .lock()
                .unwrap()
                .push((AFT_ITEM_EXEC_STATUS_GET, payload.id));
            payload.status = *self.af_status.lock().unwrap();
            Ok(())
        }

        fn va_data_get(&self, payload: &mut IsptVaData) -> Result<()> {
            self.calls
                .lock()
                .unwrap()
                .push((ISPT_ITEM_VA_DATA_GET, payload.id));
            payload.g1_h[0] = 10;
            payload.g1_v[0] = 20;
            payload.g2_h[0] = 30;
            payload.g2_v[0] = 40;
            Ok(())
        }
    }

    #[test]
    fn nvt_isp_motor_issues_verified_ioctls_and_masks_pos_flags() {
        let ioctl = MockMotorIoctl::new();
        let motor = NvtIspMotor::new(&ioctl, 0);

        assert_eq!(motor.driver_name().unwrap(), "RELMON-MS41929");
        let caps = motor.capabilities().unwrap();
        assert!(caps.has_focus && caps.has_zoom && caps.has_iris && caps.has_ircut);

        // Low 16 bits extracted cleanly (upper flag bits stripped)
        assert_eq!(motor.zoom_pos().unwrap(), 100);
        assert_eq!(motor.zoom_step(25).unwrap(), 125);
        assert_eq!(motor.zoom_pos().unwrap(), 125);

        assert_eq!(motor.focus_pos().unwrap(), 500);
        assert_eq!(
            motor.focus_range().unwrap(),
            LensRange { min: 50, max: 2000 }
        );
        assert_eq!(motor.focus_step(-600).unwrap(), 50); // clamped to min
        assert!(motor.is_focus_busy().unwrap());
        assert!(!motor.is_zoom_busy().unwrap());

        motor.set_af_enabled(true).unwrap();
        motor.set_af_step_size(16, 4, 1).unwrap();
        motor.set_af_sen_resolution(5).unwrap();
        assert!(motor.set_af_sen_resolution(12).is_err());

        assert_eq!(motor.af_status().unwrap(), AfExecStatus::Converged);
        motor.trigger_autofocus().unwrap();
        assert_eq!(motor.af_status().unwrap(), AfExecStatus::RunningOrIdle);

        let va = motor.read_va_grid().unwrap();
        assert_eq!(va[0], 100);

        assert!(motor.set_ircut(true, 1001).is_err());
        motor.set_ircut(true, 300).unwrap();
    }

    #[test]
    fn mock_lens_motor_clamps_steps_and_counts_af_triggers() {
        let mock = MockLensMotor::default();
        assert_eq!(mock.zoom_step(100).unwrap(), 100);
        assert_eq!(mock.zoom_step(-500).unwrap(), 0);
        assert_eq!(mock.focus_step(5000).unwrap(), 3020);
        mock.trigger_autofocus().unwrap();
        assert_eq!(mock.af_trigger_count(), 1);
        assert_eq!(mock.af_status().unwrap(), AfExecStatus::Converged);
    }

    #[test]
    fn va_stats_evaluator_scores_grid_and_indep_windows() {
        use crate::isp::MockIspControl;

        let mock_isp = MockIspControl::default();
        let mut va = IsptVaData::zeroed(0);
        // Center cell (row 3, col 3 -> idx 27, weight 4) has sharpness 100
        va.g1_h[27] = 25;
        va.g1_v[27] = 25;
        va.g2_h[27] = 25;
        va.g2_v[27] = 25;
        // Corner cell (idx 0, weight 1) has sharpness 10
        va.g1_h[0] = 10;
        // Pixel counts must not pollute sharpness scores
        va.g1_h_cnt[27] = 9999;
        va.g2_v_cnt[0] = 8888;
        mock_isp.set_va_data(va);

        let mut indep = IsptVaIndepData::zeroed(0);
        indep.g1_h[2] = 10;
        indep.g1_v[2] = 20;
        indep.g2_h[2] = 30;
        indep.g2_v[2] = 40;
        indep.g1_h_cnt[2] = 5000;
        indep.g2_v_cnt[2] = 5000;
        mock_isp.set_va_indep_data(indep);

        let stats = NvtIspVaStats::new(&mock_isp, 0);
        let m = stats.measure_focus_score().unwrap();
        assert_eq!(m.peak_cell, 100);
        assert_eq!(m.total_score, 110);
        assert_eq!(m.weighted_score, 100 * 4 + 10);
        assert_eq!(stats.measure_indep_window(2).unwrap(), 100);
        assert_eq!(indep.total_score(), 100);
        assert!(stats.measure_indep_window(5).is_err());
    }

    #[test]
    fn contrast_af_converges_on_synthetic_bell_curve_peak() {
        use crate::ptz::MockPanTilt;
        use std::sync::Arc;

        struct BellCurveScore {
            lens: Arc<MockLensMotor>,
            true_peak: i64,
        }

        impl FocusScoreSource for BellCurveScore {
            fn measure_score(&self) -> Result<u64> {
                let pos = i64::from(self.lens.focus_pos()?);
                let dist = (pos - self.true_peak).abs();
                Ok(100_000u64.saturating_sub((dist * dist) as u64 / 20))
            }
        }

        let lens = Arc::new(MockLensMotor::new(1171, LensRange { min: 0, max: 3020 }));
        lens.focus_to(200).unwrap();

        struct ArcLens(Arc<MockLensMotor>);
        impl LensMotor for ArcLens {
            fn zoom_pos(&self) -> Result<u16> {
                self.0.zoom_pos()
            }
            fn zoom_to(&self, t: u16) -> Result<()> {
                self.0.zoom_to(t)
            }
            fn zoom_step(&self, d: i32) -> Result<u16> {
                self.0.zoom_step(d)
            }
            fn stop_zoom(&self) -> Result<()> {
                self.0.stop_zoom()
            }
            fn focus_pos(&self) -> Result<u16> {
                self.0.focus_pos()
            }
            fn focus_range(&self) -> Result<LensRange> {
                self.0.focus_range()
            }
            fn focus_to(&self, t: u16) -> Result<()> {
                self.0.focus_to(t)
            }
            fn focus_step(&self, d: i32) -> Result<u16> {
                self.0.focus_step(d)
            }
            fn stop_focus(&self) -> Result<()> {
                self.0.stop_focus()
            }
            fn is_zoom_busy(&self) -> Result<bool> {
                self.0.is_zoom_busy()
            }
            fn is_focus_busy(&self) -> Result<bool> {
                self.0.is_focus_busy()
            }
            fn trigger_autofocus(&self) -> Result<()> {
                self.0.trigger_autofocus()
            }
            fn af_status(&self) -> Result<AfExecStatus> {
                self.0.af_status()
            }
        }

        let coord = AfPtzCoordinator::new(
            Some(MockPanTilt::default()),
            Some(ArcLens(Arc::clone(&lens))),
        );
        let score_src = BellCurveScore {
            lens: Arc::clone(&lens),
            true_peak: 1420,
        };
        let cfg = ContrastAfConfig {
            coarse_step: 80,
            fine_step: 8,
            settle_delay: Duration::ZERO,
            max_steps: 64,
            drop_tolerance_pct: 10,
        };

        let outcome = coord.run_contrast_af(&score_src, &cfg).unwrap();
        match outcome {
            AfSweepOutcome::Converged {
                focus_pos,
                best_score,
                steps_taken,
            } => {
                assert!(
                    focus_pos.abs_diff(1420) <= cfg.fine_step,
                    "expected focus_pos near 1420, got {focus_pos}"
                );
                assert!(best_score > 99_900);
                assert!(steps_taken <= cfg.max_steps);
                assert_eq!(lens.focus_pos().unwrap(), focus_pos);
            }
            other => panic!("expected Converged, got {other:?}"),
        }
    }

    #[test]
    fn manual_ptz_preempts_inflight_af_and_day_night_defers_af() {
        use crate::ptz::MockPanTilt;
        use std::sync::{Arc, Barrier};

        let coord = Arc::new(AfPtzCoordinator::new(
            Some(MockPanTilt::default()),
            Some(MockLensMotor::default()),
        ));

        // 1. Day/night IR-cut settle + deferred AF hook
        let t0 = Instant::now();
        coord.notify_day_night_transition(t0, DEFAULT_IR_AF_SETTLE_DELAY);
        assert!(!coord.take_deferred_af_due(t0 + Duration::from_millis(1499)));
        assert!(coord.take_deferred_af_due(t0 + Duration::from_millis(1500)));
        assert!(!coord.take_deferred_af_due(t0 + Duration::from_millis(2000)));

        // 2. Concurrent PTZ command preempts an in-flight contrast-AF sweep cleanly
        let enter_barrier = Arc::new(Barrier::new(2));
        let done_barrier = Arc::new(Barrier::new(2));

        struct BarrierScore {
            enter: Arc<Barrier>,
            done: Arc<Barrier>,
            calls: AtomicU64,
        }

        impl FocusScoreSource for BarrierScore {
            fn measure_score(&self) -> Result<u64> {
                if self.calls.fetch_add(1, Ordering::SeqCst) == 0 {
                    self.enter.wait();
                    self.done.wait();
                }
                Ok(500)
            }
        }

        let score_src = BarrierScore {
            enter: Arc::clone(&enter_barrier),
            done: Arc::clone(&done_barrier),
            calls: AtomicU64::new(0),
        };
        let coord_bg = Arc::clone(&coord);
        let cfg = ContrastAfConfig {
            settle_delay: Duration::ZERO,
            ..ContrastAfConfig::default()
        };

        let af_thread = std::thread::spawn(move || coord_bg.run_contrast_af(&score_src, &cfg));

        // Wait until AF sweep enters first VA read (actuator mutex is unlocked!)
        enter_barrier.wait();
        coord.ptz_move_to(900, 300, 64).unwrap();
        assert_eq!(
            coord.ptz_position().unwrap(),
            Some(PtzPosition {
                pan: 900,
                tilt: 300
            })
        );
        done_barrier.wait();

        let outcome = af_thread.join().unwrap().unwrap();
        assert!(matches!(outcome, AfSweepOutcome::Preempted { .. }));
        assert_eq!(coord.af_state(), AfCoordinatorState::Preempted);
    }
}
