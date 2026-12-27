#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FdmKind {
    Multirotor,
    FixedWing,
}

impl FdmKind {
    /// Number of normalized actuator channels consumed by the FDM:
    /// * multirotor: `[FR, AL, FL, AR]` motor throttles in 0..1
    /// * fixed wing: `[throttle 0..1, aileron -1..1, elevator -1..1, rudder -1..1]`
    pub fn actuator_channels(self) -> usize {
        4
    }

    pub fn is_multirotor(self) -> bool {
        matches!(self, FdmKind::Multirotor)
    }

    pub fn is_fixed_wing(self) -> bool {
        matches!(self, FdmKind::FixedWing)
    }
}

/// Normalized actuator command handed to an FDM.
#[derive(Clone, Debug, Default)]
pub struct ActuatorCommand {
    pub channels: Vec<f64>,
}

impl ActuatorCommand {
    pub fn zero(n: usize) -> Self {
        Self {
            channels: vec![0.0; n],
        }
    }

    pub fn from_channels<const N: usize>(channels: [f64; N]) -> Self {
        Self {
            channels: channels.to_vec(),
        }
    }

    pub fn get(&self, i: usize) -> f64 {
        self.channels.get(i).copied().unwrap_or(0.0)
    }
}
