# Battery tags and LEDs

## Battery identity

Every battery carries an NFC sticker, and a PN532 reader on USB serial sits against it, so every
log records which battery the robot ran on. Code: `frc.spectrumLib.battery`, ported from
[SpectrumBatteryLogger](https://github.com/Spectrum3847/SpectrumBatteryLogger) at 3b351b1. The
driver files are its code with the package changed, so fix bugs there too.

- The reader runs on its own low-priority daemon thread and only publishes a snapshot. Serial I/O
  never runs on the main loop or the swerve thread.
- The reading is logged inputs, so replay and anything that reacts to the battery see the same
  value. The reader polls only while disabled, so in a match the reading is the pre-match one.
- The name a phone app writes on the tag wins. `src/main/deploy/batteries.csv` names tags without
  one. The robot never writes tags.
- Missing reader, missing tag or unnamed battery is a low alert and nothing else. A reader that
  stops answering is reopened, and a serial library that cannot load is retried.
- The low-battery warning judges voltage only after the robot has rested disabled, so normal sag
  under load never trips it.

Proven on a laptop and a Pi 4, not yet on SystemCore. Still to prove there: the CH340 driver in its
kernel, permission to open the serial port, jSerialComm's native library, read range through the
battery wrap near metal, reads with the drivetrain running, and swaps while disabled.

## LEDs

One strip on a [SpectrumShine](https://github.com/Spectrum3847/SpectrumShine) board, Spectrum's own
LED controller on CAN. The board runs the
animations. The robot only says what each slot shows, so the LEDs cost the main loop a few CAN
frames when something changes. Code: `frc.spectrumLib.leds` (the board) and
`frc.robot.subsystems.leds` (what to show, from logged inputs). `Leds` defines the patterns and
what each means.

- The board is classic CAN only and must never share a bus with CAN FD traffic. If the bus ever
  runs FD, move the board (`Hardware.LED_BUS`).
- A missing board is a low alert and a board fault a medium one. Nothing else changes. A board that
  reboots or is plugged in late gets its setup again within a second. A silent board is sent a
  repeat only rarely, so an unplugged board adds no bus load.

Not yet run on the robot. Still to prove: WPILib's `CAN` reaching the board on SystemCore's bus, and
the patterns by eye.
