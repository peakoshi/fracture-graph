use thiserror::Error;

pub(crate) const SCALE: i128 = 1 << 32;

/// Signed Q32.32, with 32 fractional bits in an `i64`.
///
/// A raw bit represents 2^-32 units. Ratio conversion truncates toward zero.
#[derive(Clone, Copy, Debug, Default, Eq, Ord, PartialEq, PartialOrd, Hash)]
pub struct Fixed(i64);

/// A failed Q32.32 conversion.
#[derive(Clone, Copy, Debug, Eq, Error, PartialEq)]
pub enum FixedError {
    #[error("fixed-point denominator is zero")]
    DivisionByZero,
    #[error("value does not fit in Q32.32")]
    Overflow,
}

impl Fixed {
    pub const ZERO: Self = Self(0);
    pub const ONE: Self = Self(SCALE as i64);
    pub const MIN: Self = Self(i64::MIN);
    pub const MAX: Self = Self(i64::MAX);

    /// Wraps an exact raw bit pattern.
    pub const fn from_bits(bits: i64) -> Self {
        Self(bits)
    }

    pub const fn to_bits(self) -> i64 {
        self.0
    }

    /// Converts any signed 32-bit integer exactly.
    pub const fn from_i32(value: i32) -> Self {
        Self((value as i64) << 32)
    }

    /// Divides two integers, truncating the result toward zero at Q32.32 precision.
    ///
    /// ```
    /// use fracture_graph::Fixed;
    /// assert_eq!(Fixed::from_ratio(-1, 3)?.to_bits(), -1_431_655_765);
    /// # Ok::<(), fracture_graph::FixedError>(())
    /// ```
    pub fn from_ratio(numerator: i64, denominator: i64) -> Result<Self, FixedError> {
        if denominator == 0 {
            return Err(FixedError::DivisionByZero);
        }
        let quotient = i128::from(numerator) * SCALE / i128::from(denominator);
        i64::try_from(quotient)
            .map(Self)
            .map_err(|_| FixedError::Overflow)
    }

    /// Adds two values, returning `None` on overflow.
    pub fn checked_add(self, other: Self) -> Option<Self> {
        self.0.checked_add(other.0).map(Self)
    }

    pub(crate) fn wide(self) -> i128 {
        i128::from(self.0)
    }

    pub(crate) fn clamp_bits(bits: i128) -> Self {
        Self(bits.clamp(i128::from(i64::MIN), i128::from(i64::MAX)) as i64)
    }
}

/// Three Q32.32 components. The containing field specifies their units.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Vec3 {
    pub x: Fixed,
    pub y: Fixed,
    pub z: Fixed,
}

impl Vec3 {
    pub const ZERO: Self = Self::new(Fixed::ZERO, Fixed::ZERO, Fixed::ZERO);

    pub const fn new(x: Fixed, y: Fixed, z: Fixed) -> Self {
        Self { x, y, z }
    }

    pub(crate) fn wide(self) -> [i128; 3] {
        [self.x.wide(), self.y.wide(), self.z.wide()]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ratio_and_sum_at_range_boundaries() {
        assert_eq!(Fixed::from_i32(i32::MIN), Fixed::MIN);
        assert_eq!(Fixed::from_ratio(i64::MIN, SCALE as i64), Ok(Fixed::MIN));
        assert_eq!(Fixed::from_ratio(i64::MIN, -1), Err(FixedError::Overflow));
        assert_eq!(Fixed::from_ratio(0, 0), Err(FixedError::DivisionByZero));
        assert_eq!(Fixed::from_ratio(1, i64::MIN), Ok(Fixed::ZERO));
        assert_eq!(Fixed::from_ratio(1, -3), Fixed::from_ratio(-1, 3));
        assert_eq!(Fixed::MAX.checked_add(Fixed::from_bits(1)), None);
        assert_eq!(Fixed::MIN.checked_add(Fixed::from_bits(-1)), None);
    }
}
