# Passive stock mBot2 qualification

Run after the bounded simulation screen. Use the same stock assembly and keep
the robot unpowered and disarmed throughout. Retain the confirmed idle-release
firmware and the existing [device recovery record](https://github.com/bjoernellens1/OpenMBot/issues/61).

1. Tare the scale and record instrument resolution and calibration uncertainty.
   Weigh the complete robot three times, lifting and repositioning it between
   readings. Record mass in grams and the configuration included in the weight.
2. With the robot level, support both tires on one horizontal support line and
   the caster on a separate horizontal, tared scale. Adjust risers to level the
   axle frame. Measure the horizontal spacing from the tire support line to the
   caster's vertical reaction line. Repeat three times. With total mass `M`,
   caster scale reading `C_level` in the same mass units and spacing `L_level`,
   the forward centre of mass is `x = L_level * C_level / M`. The nominal
   reaction is 171.63 g for `L_level = 60.14 mm`.
3. Raise the caster platform to a known nose-up angle. Keep both support
   surfaces horizontal so their scale reactions are vertical. Measure the pitch
   `θ` relative to the level chassis datum and the new horizontal support
   spacing `L_tilt`. Keep hands and guides clear while reading the scale.
   Record three repeats of pitch, spacing and the caster reading `C_tilt`.
   The vertical centre of mass is

   ```text
   z = (x * cos(θ) - L_tilt * C_tilt / M) / sin(θ)
   ```

   Use a positive angle for nose-up and radians for the trigonometric
   functions. Use the same length units for both spacings and both centres
   of mass.

4. With the tires on a level surface, slowly tilt the robot by hand until the
   first chassis contact. Record pitch from the same datum, first contacting
   part and contact location, support height and tire radius. Repeat three times.
   Keep the robot supported by hand throughout the tilt.

| Measurement | Repeat 1 | Repeat 2 | Repeat 3 | Instrument uncertainty |
| --- | --- | --- | --- | --- |
| Complete mass (g) | | | | |
| Level caster reaction (g) | | | | |
| Level horizontal spacing (mm) | | | | |
| Tilt fixture pitch (°) | | | | |
| Tilted caster reaction (g) | | | | |
| Tilted horizontal spacing (mm) | | | | |
| First chassis contact angle (°) | | | | |
| First contact part and axle-frame point (mm) | | | | |
| Axle support height and tire radius (mm) | | | | |

Publish the raw readings, the mean and sample standard deviation of each
repeated result, and the propagated instrument uncertainty for `x` and `z`. Use the same `M` in both
equations when propagating the scale uncertainty.
Keep the fixture pose, support points and instrument details with the readings.
Update the parameters supported by the measurements and replay the same selected
simulation policies with the updated values.

Physical policy trials require separately measured sensing and write cadence,
restraint, supervision and an independent shutdown. Keep flip training behind
the contact and energy-loss checks.
