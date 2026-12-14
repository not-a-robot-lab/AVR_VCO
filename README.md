# AVR_VCO
Analog 1v/oct VCO using AVR32DB32 internal CCL, opamps and comparator.
This VCO is heavily inspired by Moritz Klein VCO. The exponential convertor is a direct copy but the cd40106 schmitt trigger inverter is replaced by the AVR internal CCL and then it is amplified by an internal opamp and for PWM an internal analog comparator compares the sawooth with a digital triangle LFO that is sent to the internal 10bit DAC. I added a sub-oscillator using a CCL based flipflop (but as I picked the wrong pin for it, I needed to fix it in firmware).

This is a proof of concept. There are alot of unused pins for future use.
