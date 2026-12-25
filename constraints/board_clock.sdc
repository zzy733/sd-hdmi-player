create_clock -name clk_24m -period 41.667 [get_ports {clk_24m}]

derive_clocks

set_clock_groups -exclusive -group {clk_24m}
