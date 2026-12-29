# Source generation time, Linux CLOCK_MONOTONIC ns on the controller host.
# Preserve this time and sequence on retransmission. Start sequences at 1.
uint64 monotonic_ns
uint64 sequence
# rad/s, left then right. Each arm uses J1 J2 J7 J3 J4 J5 J6.
float64[14] velocity
