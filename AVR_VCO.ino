// Klein relaxation VCO on AVR32DB32 (DxCore)
//
// Signal path (see klein_vco_avr32db32.svg):
//   cap node -> PD1 -> LUT2 IN1 (Schmitt NOT) -> PD3 -> diode back to cap node
//   cap node -> PD1 -> OP0 (+) follower -> PD2 (OP0 OUT)
//   PD2 -- external wire --> PD4 (ladder bottom of OP1)
//   OP1 = INVERTING PGA: + input = VDD/2 (internal), signal enters at the
//   ladder bottom (PD4), ladder top = OP1 OUT, wiper5 = gain of 3 -> PD5.
//   The saw therefore comes out inverted (rising ramp) around VDD/2.
//   PD5 -> 1 uF -> TL074 A (gain about 5, see note in setup) -> crossfade pot, saw end
//   LUT2 rising edge (PD3) -> interrupt -> firmware toggles PC3 (divide by 2)
//   PC3 -> TL074 B (DC-coupled, gain 2, Rg to +5 V) -> crossfade pot, sub end
//   pot wiper -> TL074 C follower -> 1k -> OSC OUT
//   AC1: N0 = PD5 (amplified saw), P3 = PD6 (DAC0 output) -> PWM out
//   AC1 OUT -> TL074 D (DC-coupled, gain 2, Rg to +5 V) -> 1k -> pulse out
//
// PWM: software triangle LFO moves the DAC0 threshold.
//   rate pot   -> POT_RATE   (about 0.05 Hz .. 20 Hz, exponential)
//   amount pot -> POT_AMOUNT (0 = fixed 50 % centre, max = full range)
//
// NOTE: names were fixed after a first compile and checked against the
// DxCore Logic, Comparator and Opamp READMEs, but this has still not been
// compiled by me. The three libraries all define out:: and in_p::, so the Logic
// and Comparator enums must be written with their namespace (logic::, comparator::).

#include <Arduino.h>
#include <Logic.h>
#include <Comparator.h>
#include <Opamp.h>

const uint8_t POT_RATE   = PIN_PF2;   // LFORATE   (ADC pins on the DB are PD, PE, PF)
const uint8_t POT_AMOUNT = PIN_PF3;   // PWMAMOUNT

// DAC0 codes (10 bit, VDD reference) that sweep the amplified saw.
// Saw is centred on VDD/2 and amplified by 3 (inverted), so roughly 1.5 V .. 3.5 V.
// Measure the real swing on PD5 and trim these two numbers.
const int32_t PW_MIN = 307;   // ~1.5 V at VDD = 5 V
const int32_t PW_MAX = 716;   // ~3.5 V at VDD = 5 V
const int32_t PW_MID = (PW_MIN + PW_MAX) / 2;
const int32_t PW_HALF = (PW_MAX - PW_MIN) / 2;

const float LFO_MIN_HZ = 0.05f;
const float LFO_MAX_HZ = 20.0f;

uint32_t lfoPhase = 0;     // 32 bit phase accumulator
uint32_t lastMicros = 0;

// Called from the CCL interrupt on every rising edge of the LUT2 output.
void subToggle() {
  PORTC.OUTTGL = PIN3_bm;   // PC3 = SUBOSC, one octave below the saw
}

void setup() {
  // ---- LUT2: NOT of IN1 (PD1), output on PD3 --------------------------
  // Truth table index = {IN2, IN1, IN0}. Output = 1 when IN1 = 0:
  // indices 0,1,4,5 -> 0b00110011 = 0x33
  Logic2.enable  = true;
  Logic2.input0  = in::masked;
  Logic2.input1  = in::input;     // PD1 (VERIFY: name of the "pin" option)
  Logic2.input2  = in::masked;
  Logic2.output  = logic::out::enable;   // PD3
  Logic2.truth   = 0x33;

  // Sub oscillator in firmware: every rising edge of the LUT2 output toggles
  // PC3, which divides the oscillator by 2. The interrupt must be attached
  // before init().
  PORTC.DIRSET = PIN3_bm;
  PORTC.OUTCLR = PIN3_bm;
  Logic2.attachInterrupt(subToggle, RISING);

  Logic2.init();

  // The Schmitt input level on PD1 is the default, nothing to set here.
  // The digital input buffer on PD1 is switched back on at the end of setup(),
  // because the op-amp init may turn it off (PD1 is also the analog input of OP0).

  Logic::start();

  // ---- OP0: unity follower, PD1 -> PD2 --------------------------------
  Opamp0.input_p = in_p::pin;     // PD1
  Opamp0.input_n = in_n::output;  // internal follower, no external feedback
  Opamp0.output  = out::enable;   // PD2
  Opamp0.enable  = enable::always_on;   // needed, otherwise the op-amp stays off
  Opamp0.init();

  // ---- OP1: inverting PGA, PD4 -> PD5 ----------------------------------
  // The ladder bottom has no VDD/2 option on this chip (only off, INP, INN,
  // DAC, link and GND), so a non-inverting x4 around VDD/2 is not possible and
  // x4 around GND would clip against the 5 V rail. Instead OP1 is inverting:
  //   + input = VDD/2 (internal), signal (PD2 wired to PD4) enters at the
  //   ladder bottom, ladder top = OP1 output, wiper5 = gain of 3.
  //   Vout = VDD/2 - 3 * (Vsaw - VDD/2)
  Opamp1.input_p       = in_p::vdd_div2;
  Opamp1.input_n       = in_n::wiper;
  Opamp1.ladder_top    = top::output;
  Opamp1.ladder_bottom = bottom::in_p;   // the PD4 pad
  Opamp1.ladder_wiper  = wiper::wiper5;
  Opamp1.output        = out::enable;    // PD5
  Opamp1.enable        = enable::always_on;
  Opamp1.init();

  Opamp::start();                 // start the op-amps

  // ---- DAC0: threshold for the comparator, output on PD6 --------------
  VREF.DAC0REF = VREF_REFSEL_VDD_gc;           // ratiometric to VDD
  DAC0.CTRLA   = DAC_ENABLE_bm | DAC_OUTEN_bm; // output on PD6
  DAC0.DATA    = (uint16_t)PW_MID << 6;        // 10 bit, left aligned

  // ---- AC1: P3 (PD6 = DAC0) versus N0 (PD5 = amplified saw) ------------
  Comparator1.input_p    = comparator::in_p::in3;     // PD6
  Comparator1.input_n    = comparator::in_n::in0;     // PD5
  Comparator1.hysteresis = comparator::hyst::small;   // stops chatter on the slow ramp
  Comparator1.output     = comparator::out::enable;   // AC output pin (PA7 by default)
  Comparator1.init();
  Comparator1.start();

  // Switch the digital input buffer on PD1 back on (ISC bits = 0) so LUT2 can
  // see the cap node. The op-amp init may have disabled it.
  PORTD.PIN1CTRL &= ~PORT_ISC_gm;

  lastMicros = micros();
}

void loop() {
  // Time step for the phase accumulator.
  uint32_t now = micros();
  uint32_t dt  = now - lastMicros;
  lastMicros = now;

  // Rate pot -> exponential frequency.
  float r    = analogRead(POT_RATE) / 1023.0f;
  float freq = LFO_MIN_HZ * powf(LFO_MAX_HZ / LFO_MIN_HZ, r);
  // phase step = freq * dt(us) * 2^32 / 1e6
  lfoPhase += (uint32_t)(freq * 4294.967296f * (float)dt);

  // Triangle, bipolar: -32768 .. +32767
  uint16_t t   = lfoPhase >> 16;
  int32_t  tri = (t < 32768) ? (int32_t)t * 2 : (int32_t)(65535 - t) * 2;
  int32_t  lfo = tri - 32768;

  // Amount pot scales the depth (0 .. 1023).
  int32_t amt = analogRead(POT_AMOUNT);
  int32_t off = (lfo * amt) >> 10;                 // about +-32768 at full
  int32_t code = PW_MID + (off * PW_HALF) / 32768;

  if (code < PW_MIN) code = PW_MIN;
  if (code > PW_MAX) code = PW_MAX;
  DAC0.DATA = (uint16_t)code << 6;
}
