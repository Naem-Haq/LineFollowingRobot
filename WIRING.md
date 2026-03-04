# LineFollowingRobot Wiring Guide

This document lists exactly what connects to what for the Arduino Nano + L298N + 7 IR sensor build.

## Safety first

- The circuit has two voltage domains: about `12V` (motors) and `5V` (logic).
- `+12V` must go only to the L298N `+12V` input.
- Do not connect Arduino pins or sensor power to `+12V`.
- Ensure all grounds are connected together (common ground).

## Power connections

1. Wire the two 4xAA holders in series to make one pack (about 12V).
2. Battery pack `+` -> L298N `+12V`.
3. Battery pack `-` -> L298N `GND`.
4. L298N `+5V` -> Arduino Nano `VIN` (as required by your course slides).
5. L298N `GND` -> Arduino Nano `GND`.
6. Arduino `5V` -> IR sensors `VCC` rail.
7. Arduino `GND` -> IR sensors `GND` rail.

## Motor connections

- Left motor leads -> one L298N motor output pair (`OUT1`, `OUT2`).
- Right motor leads -> other L298N motor output pair (`OUT3`, `OUT4`).

If direction is reversed, swap the two wires of that motor.

## L298N control wiring to Nano

- L298N `ENA` -> Nano `D5` (PWM)
- L298N `IN1` -> Nano `D8`
- L298N `IN2` -> Nano `D9`
- L298N `IN3` -> Nano `D10`
- L298N `IN4` -> Nano `D11`
- L298N `ENB` -> Nano `D6` (PWM)

## IR sensor digital signal wiring (left to right)

- Sensor 0 (far left) `DO` -> Nano `D2`
- Sensor 1 `DO` -> Nano `D3`
- Sensor 2 `DO` -> Nano `D4`
- Sensor 3 (center) `DO` -> Nano `D7`
- Sensor 4 `DO` -> Nano `A0`
- Sensor 5 `DO` -> Nano `A1`
- Sensor 6 (far right) `DO` -> Nano `A2`

## Software files

- Main code: `LineFollowerNano.ino`
- This wiring doc: `WIRING.md`

## Bring-up checklist

1. Confirm there is no `+12V` wire going to Arduino pins.
2. Confirm common `GND` between L298N, Nano, and sensors.
3. Upload `LineFollowerNano.ino` by USB.
4. Lift wheels off the table and test motor direction first.
5. Put robot on track and tune PID values (`KP`, `KD`, base PWM constants).
