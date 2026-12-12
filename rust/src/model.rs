//! Per-model limits. Values come from each model's manual (feedback ranges,
//! section 4.1.3) and datasheet (rated/peak torque).

use std::str::FromStr;

use crate::error::Error;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Model {
    Rs01,
    Rs03,
    Rs04,
    EduLite05,
}

impl Model {
    /// Peak torque in N*m. Also the torque range used to decode feedback.
    pub const fn peak_torque_nm(self) -> f64 {
        match self {
            Model::Rs01 => 17.0,
            Model::Rs03 => 60.0,
            Model::Rs04 => 120.0,
            Model::EduLite05 => 6.0,
        }
    }

    /// Rated (continuous, with heat sinking) torque in N*m.
    pub const fn rated_torque_nm(self) -> f64 {
        match self {
            Model::Rs01 => 6.0,
            Model::Rs03 => 20.0,
            Model::Rs04 => 40.0,
            Model::EduLite05 => 1.8,
        }
    }

    /// Range used to decode velocity feedback: +-this many rad/s.
    pub fn velocity_range_rad_s(self) -> f64 {
        match self {
            Model::Rs01 => 44.0,
            Model::Rs03 => 20.0,
            Model::Rs04 => 15.0,
            Model::EduLite05 => 50.0,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Model::Rs01 => "RS01",
            Model::Rs03 => "RS03",
            Model::Rs04 => "RS04",
            Model::EduLite05 => "EduLite05",
        }
    }
}

impl FromStr for Model {
    type Err = Error;
    fn from_str(s: &str) -> Result<Self, Error> {
        match s.to_ascii_lowercase().as_str() {
            "rs01" | "rs-01" | "o1" => Ok(Model::Rs01),
            "rs03" | "rs-03" | "o3" => Ok(Model::Rs03),
            "rs04" | "rs-04" | "o4" => Ok(Model::Rs04),
            "edulite05" | "edulite" | "o5" => Ok(Model::EduLite05),
            other => Err(Error::Invalid(format!("unknown motor model '{other}'"))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rated_is_below_peak() {
        for m in [Model::Rs01, Model::Rs03, Model::Rs04, Model::EduLite05] {
            assert!(m.rated_torque_nm() < m.peak_torque_nm());
        }
    }

    #[test]
    fn parses_names() {
        assert_eq!("rs-04".parse::<Model>().unwrap(), Model::Rs04);
        assert!("rs99".parse::<Model>().is_err());
    }
}
