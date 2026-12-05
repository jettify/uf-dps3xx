#![no_std]
#![doc = include_str!("../README.md")]

mod bus;
mod calibration;
mod config;
mod device;
mod device_internal;
mod register;

pub use config::Config;
pub use config::ConfigError;
pub use config::FifoConfig;
pub use config::InterruptConfig;
pub use config::MeasurementConfig;
pub use config::Mode;
pub use config::Oversampling;
pub use config::Rate;
pub use config::TemperatureSource;
pub use device::Dps3xx;
pub use device::Error;
pub use device::FifoEntry;
pub use device::FifoStatus;
pub use device::I2cAddress;
pub use device::InitStage;
pub use device::InterruptStatus;
pub use device::Poll;
pub use device::RawSample;
pub use device::Sample;
pub use device::Status;

pub mod advanced {
    pub use crate::device_internal::calc_busy_time_ms;
    pub use crate::device_internal::calc_total_wait_ms;
    pub use crate::device_internal::BUSYTIME_FAILSAFE_MS;
    pub use crate::register::Register;
}

#[cfg(feature = "async")]
pub use device::AsyncDps3xx;
