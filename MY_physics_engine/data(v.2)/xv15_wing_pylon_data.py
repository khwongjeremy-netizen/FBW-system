"""Rotor-to-wing induction inputs from NASA CR-166536 (TR-1195-2 Rev. A)."""


# NASA CR-166536 Appendix B, p. B-33: (K_XRW, X_RW0, X_RW1, X_RW2).
# Appendix A, p. A-52, specifies dimensionless, dimensionless, per degree,
# and per degree squared, respectively. Use the report mast angle in degrees.
ROTOR_WING_INDUCTION = (0.26, 0.0806, 0.00003341, 0.000007386)
