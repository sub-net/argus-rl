//! ISP 3DNR hardware motion detection (`ISPT_ITEM_MD_STA`, `0xc0046332`).
//!
//! Reference: `abi-spec/10-motion-detect-md.md` §8.
//!
//! When `videoproc` 3DNR is active (`HD_VIDEOPROC_CTRL.func` bit `0x00010000`),
//! `nvt_isp.ko` exposes a read-only `8 x 8` motion-percentage grid (`0..=100`
//! per sector) via `/dev/nvt_isp` with zero extra `videoproc` paths or DMA pools.

use std::time::{Duration, Instant};

use crate::isp::IspControl;
use crate::{BoardError, Result};

/// Read ISP 3DNR `8 x 8` motion-percentage grid (`_IOWR('c', 0x32, 4)`, 264 B payload).
pub const ISPT_ITEM_MD_STA: u32 = 0xc004_6332;

/// Read raw ISP 3DNR motion buffer (`_IOWR('c', 0x31, 4)`, 1036 B payload).
pub const ISPT_ITEM_MD_DATA: u32 = 0xc004_6331;

/// Payload size in bytes for [`IsptMdSta`] (`0x108`).
pub const ISPT_MD_STA_SIZE: usize = 0x108;

/// Payload size in bytes for [`IsptMdData`] (`0x40c`).
pub const ISPT_MD_DATA_SIZE: usize = 0x40c;

/// Number of columns in the ISP 3DNR MD grid.
pub const MD_GRID_COLS: usize = 8;
/// Number of rows in the ISP 3DNR MD grid.
pub const MD_GRID_ROWS: usize = 8;
/// Total sectors in the `8 x 8` ISP 3DNR MD grid.
pub const MD_GRID_BLOCKS: usize = MD_GRID_COLS * MD_GRID_ROWS;

/// Default per-sector motion percentage threshold (`0..=100`) to count a block active.
pub const DEFAULT_MD_BLOCK_THRESHOLD: u32 = 15;
/// Default minimum active blocks (out of 64) required to trigger motion.
pub const DEFAULT_MD_MIN_ACTIVE_BLOCKS: u32 = 2;
/// Default motion cooldown hold duration after the last active reading.
pub const DEFAULT_MD_COOLDOWN: Duration = Duration::from_secs(5);

/// 264-byte (`0x108`) verified payload for `ISPT_ITEM_MD_STA` (`0xc0046332`).
///
/// Reference: `abi-spec/10-motion-detect-md.md` §8.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IsptMdSta {
    /// `0x000`: Input ISP channel ID (`0..=4`; `0` on `IPC_56064M8MP`).
    pub isp_id: u32,
    /// `0x004`: Output validity flag (`1` = 3DNR MD stats available, `0` = unavailable).
    pub valid: u32,
    /// `0x008`: Row-major `8 x 8` grid of active 3DNR motion percentages (`0..=100` per cell).
    pub grid: [u32; MD_GRID_BLOCKS],
}

const _: () = assert!(std::mem::size_of::<IsptMdSta>() == ISPT_MD_STA_SIZE);
const _: () = assert!(std::mem::offset_of!(IsptMdSta, isp_id) == 0x000);
const _: () = assert!(std::mem::offset_of!(IsptMdSta, valid) == 0x004);
const _: () = assert!(std::mem::offset_of!(IsptMdSta, grid) == 0x008);

impl IsptMdSta {
    /// Create a zero-initialized `IsptMdSta` for `isp_id`.
    pub const fn zeroed(isp_id: u32) -> Self {
        Self {
            isp_id,
            valid: 0,
            grid: [0; MD_GRID_BLOCKS],
        }
    }

    /// Returns `true` when the kernel reported valid 3DNR MD statistics (`valid != 0`).
    pub const fn is_valid(&self) -> bool {
        self.valid != 0
    }
}

/// 1036-byte (`0x40c`) verified payload for `ISPT_ITEM_MD_DATA` (`0xc0046331`).
///
/// Reference: `abi-spec/10-motion-detect-md.md` §8.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IsptMdData {
    /// `0x000`: Input ISP channel ID (`0..=4`).
    pub isp_id: u32,
    /// `0x004`: Direct copy of the `0x408`-byte ISP MD buffer.
    pub raw: [u8; 1032],
}

const _: () = assert!(std::mem::size_of::<IsptMdData>() == ISPT_MD_DATA_SIZE);
const _: () = assert!(std::mem::offset_of!(IsptMdData, isp_id) == 0x000);
const _: () = assert!(std::mem::offset_of!(IsptMdData, raw) == 0x004);

impl IsptMdData {
    /// Create a zero-initialized `IsptMdData` for `isp_id`.
    pub const fn zeroed(isp_id: u32) -> Self {
        Self {
            isp_id,
            raw: [0; 1032],
        }
    }
}

/// Configuration for [`MotionDetector`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MotionConfig {
    /// ISP channel ID (`0` on `IPC_56064M8MP`).
    pub isp_id: u32,
    /// Per-sector percentage (`1..=100`) at or above which a sector counts as active.
    pub block_threshold: u32,
    /// Minimum number of active enabled sectors required to trigger motion (`1..=64`).
    pub min_active_blocks: u32,
    /// Duration to keep `active = true` after the last triggered sample.
    pub cooldown: Duration,
    /// Row-major `8 x 8` inclusion mask (`true` = monitor sector, `false` = ignore).
    pub mask: [bool; MD_GRID_BLOCKS],
}

impl Default for MotionConfig {
    fn default() -> Self {
        Self {
            isp_id: 0,
            block_threshold: DEFAULT_MD_BLOCK_THRESHOLD,
            min_active_blocks: DEFAULT_MD_MIN_ACTIVE_BLOCKS,
            cooldown: DEFAULT_MD_COOLDOWN,
            mask: [true; MD_GRID_BLOCKS],
        }
    }
}

impl MotionConfig {
    fn validate(&self) -> Result<()> {
        if self.block_threshold == 0 || self.block_threshold > 100 {
            return Err(BoardError::InvalidArgument(format!(
                "motion block_threshold {} out of range 1..=100",
                self.block_threshold
            )));
        }
        let enabled = self.mask.iter().filter(|&&m| m).count() as u32;
        if enabled == 0 {
            return Err(BoardError::InvalidArgument(
                "motion ROI mask has zero enabled blocks".to_owned(),
            ));
        }
        if self.min_active_blocks == 0 || self.min_active_blocks > enabled {
            return Err(BoardError::InvalidArgument(format!(
                "motion min_active_blocks {} out of range 1..={enabled}",
                self.min_active_blocks
            )));
        }
        Ok(())
    }
}

/// Snapshot of current hardware motion detection status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MotionStatus {
    /// Whether motion is currently active (including cooldown hold).
    pub active: bool,
    /// Peak motion percentage (`0..=100`) across enabled sectors in the latest valid grid.
    pub score: u32,
    /// Count of enabled sectors meeting `block_threshold` in the latest valid grid.
    pub active_blocks: u32,
    /// Total enabled sectors in the configured mask (64 when full-frame).
    pub total_blocks: u32,
    /// Whether the latest ISP 3DNR MD readout had `valid != 0`.
    pub valid: bool,
}

impl Default for MotionStatus {
    fn default() -> Self {
        Self {
            active: false,
            score: 0,
            active_blocks: 0,
            total_blocks: MD_GRID_BLOCKS as u32,
            valid: false,
        }
    }
}

/// Stateful evaluator for ISP 3DNR `8 x 8` motion statistics with threshold,
/// ROI mask, cooldown hold, and rising-edge event counting.
#[derive(Debug, Clone)]
pub struct MotionDetector {
    config: MotionConfig,
    status: MotionStatus,
    events_total: u64,
    last_trigger_at: Option<Instant>,
    last_event_at: Option<Instant>,
}

impl MotionDetector {
    /// Construct a detector with the given [`MotionConfig`].
    pub fn new(config: MotionConfig) -> Result<Self> {
        config.validate()?;
        let total_blocks = config.mask.iter().filter(|&&m| m).count() as u32;
        Ok(Self {
            config,
            status: MotionStatus {
                total_blocks,
                ..MotionStatus::default()
            },
            events_total: 0,
            last_trigger_at: None,
            last_event_at: None,
        })
    }

    /// Construct a detector with default sensitivity (`block_threshold=15`, `min_active_blocks=2`, `cooldown=5s`).
    pub fn with_defaults() -> Self {
        Self::new(MotionConfig::default()).expect("default MotionConfig is valid")
    }

    /// Poll `/dev/nvt_isp` (or [`crate::MockIspControl`]) and update motion state.
    pub fn poll<I: IspControl + ?Sized>(&mut self, isp: &I) -> Result<MotionStatus> {
        let sta = isp.poll_md_sta(self.config.isp_id)?;
        Ok(self.evaluate_at(&sta, Instant::now()))
    }

    /// Evaluate a raw `IsptMdSta` sample at `Instant::now()`.
    pub fn evaluate(&mut self, sta: &IsptMdSta) -> MotionStatus {
        self.evaluate_at(sta, Instant::now())
    }

    /// Deterministic evaluation at an explicit timestamp (ideal for unit tests).
    pub fn evaluate_at(&mut self, sta: &IsptMdSta, now: Instant) -> MotionStatus {
        let was_active = self.status.active;
        let total_blocks = self.config.mask.iter().filter(|&&m| m).count() as u32;

        if !sta.is_valid() {
            let active = self.in_cooldown(now);
            self.status = MotionStatus {
                active,
                score: 0,
                active_blocks: 0,
                total_blocks,
                valid: false,
            };
            return self.status;
        }

        let mut active_blocks: u32 = 0;
        let mut peak_score: u32 = 0;

        for (&cell, &enabled) in sta.grid.iter().zip(self.config.mask.iter()) {
            if !enabled {
                continue;
            }
            let clamped = cell.min(100);
            if clamped > peak_score {
                peak_score = clamped;
            }
            if clamped >= self.config.block_threshold {
                active_blocks += 1;
            }
        }

        let triggered = active_blocks >= self.config.min_active_blocks;
        if triggered {
            self.last_trigger_at = Some(now);
        }
        let active = triggered || self.in_cooldown(now);
        if !was_active && active {
            self.events_total = self.events_total.saturating_add(1);
            self.last_event_at = Some(now);
        }

        self.status = MotionStatus {
            active,
            score: peak_score,
            active_blocks,
            total_blocks,
            valid: true,
        };
        self.status
    }

    /// Latest evaluated motion status.
    pub const fn status(&self) -> MotionStatus {
        self.status
    }

    /// Cumulative rising-edge motion events detected since startup.
    pub const fn events_total(&self) -> u64 {
        self.events_total
    }

    /// Timestamp of the most recent rising-edge motion event, if any.
    pub const fn last_event_at(&self) -> Option<Instant> {
        self.last_event_at
    }

    /// Current configuration.
    pub const fn config(&self) -> &MotionConfig {
        &self.config
    }

    /// Replace detector configuration after validation.
    pub fn set_config(&mut self, config: MotionConfig) -> Result<()> {
        config.validate()?;
        self.status.total_blocks = config.mask.iter().filter(|&&m| m).count() as u32;
        self.config = config;
        Ok(())
    }

    fn in_cooldown(&self, now: Instant) -> bool {
        match self.last_trigger_at {
            Some(last) => {
                !self.config.cooldown.is_zero()
                    && now.saturating_duration_since(last) < self.config.cooldown
            }
            None => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::isp::MockIspControl;

    #[test]
    fn motion_detector_triggers_holds_cooldown_and_counts_rising_edges() {
        let mut det = MotionDetector::new(MotionConfig {
            block_threshold: 20,
            min_active_blocks: 2,
            cooldown: Duration::from_secs(5),
            ..MotionConfig::default()
        })
        .unwrap();

        let t0 = Instant::now();

        // Single block above threshold does NOT trigger (need 2)
        let mut sta = IsptMdSta::zeroed(0);
        sta.valid = 1;
        sta.grid[0] = 45;
        let st = det.evaluate_at(&sta, t0);
        assert!(!st.active);
        assert_eq!(st.active_blocks, 1);
        assert_eq!(st.score, 45);
        assert_eq!(st.total_blocks, 64);
        assert!(st.valid);
        assert_eq!(det.events_total(), 0);

        // Second block crosses threshold -> rising edge event #1
        sta.grid[10] = 80;
        let st = det.evaluate_at(&sta, t0 + Duration::from_secs(1));
        assert!(st.active);
        assert_eq!(st.active_blocks, 2);
        assert_eq!(st.score, 80);
        assert_eq!(det.events_total(), 1);
        assert_eq!(det.last_event_at(), Some(t0 + Duration::from_secs(1)));

        // Still active on next sample -> does NOT increment events_total
        let st = det.evaluate_at(&sta, t0 + Duration::from_secs(2));
        assert!(st.active);
        assert_eq!(det.events_total(), 1);

        // Motion drops to 0, but within 5s cooldown (t0 + 6s, 4s after last trigger at t0 + 2s)
        let idle = IsptMdSta {
            isp_id: 0,
            valid: 1,
            grid: [0; MD_GRID_BLOCKS],
        };
        let st = det.evaluate_at(&idle, t0 + Duration::from_secs(6));
        assert!(st.active);
        assert_eq!(st.active_blocks, 0);
        assert_eq!(st.score, 0);
        assert_eq!(det.events_total(), 1);

        // Cooldown expires at t0 + 7s (5s after last trigger at t0 + 2s)
        let st = det.evaluate_at(&idle, t0 + Duration::from_secs(7));
        assert!(!st.active);
        assert_eq!(det.events_total(), 1);

        // New motion triggers event #2
        let st = det.evaluate_at(&sta, t0 + Duration::from_secs(8));
        assert!(st.active);
        assert_eq!(det.events_total(), 2);
    }

    #[test]
    fn roi_mask_ignores_disabled_sectors_and_invalid_sta_does_not_trigger() {
        let mut mask = [false; MD_GRID_BLOCKS];
        mask[0] = true;
        mask[1] = true;
        let mut det = MotionDetector::new(MotionConfig {
            block_threshold: 10,
            min_active_blocks: 1,
            cooldown: Duration::ZERO,
            mask,
            ..MotionConfig::default()
        })
        .unwrap();

        let now = Instant::now();
        let mut sta = IsptMdSta::zeroed(0);
        sta.valid = 1;
        sta.grid[63] = 100; // masked out
        let st = det.evaluate_at(&sta, now);
        assert!(!st.active);
        assert_eq!(st.score, 0);
        assert_eq!(st.total_blocks, 2);

        // Invalid sample (valid = 0) never triggers even with high grid values
        sta.valid = 0;
        sta.grid[0] = 100;
        let st = det.evaluate_at(&sta, now);
        assert!(!st.active);
        assert!(!st.valid);
    }

    #[test]
    fn poll_integrates_with_mock_isp_control() {
        let mock = MockIspControl::default();
        let mut grid = [0u32; MD_GRID_BLOCKS];
        grid[3] = 50;
        grid[4] = 60;
        mock.set_md_grid(true, grid);

        let mut det = MotionDetector::with_defaults();
        let st = det.poll(&mock).unwrap();
        assert!(st.active);
        assert_eq!(st.active_blocks, 2);
        assert_eq!(st.score, 60);
        assert_eq!(det.events_total(), 1);
    }

    #[test]
    fn rejects_invalid_motion_configs() {
        assert!(
            MotionDetector::new(MotionConfig {
                block_threshold: 0,
                ..MotionConfig::default()
            })
            .is_err()
        );
        assert!(
            MotionDetector::new(MotionConfig {
                block_threshold: 101,
                ..MotionConfig::default()
            })
            .is_err()
        );
        assert!(
            MotionDetector::new(MotionConfig {
                mask: [false; MD_GRID_BLOCKS],
                ..MotionConfig::default()
            })
            .is_err()
        );
        assert!(
            MotionDetector::new(MotionConfig {
                min_active_blocks: 65,
                ..MotionConfig::default()
            })
            .is_err()
        );
    }
}
