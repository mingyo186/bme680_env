# Copyright 2025 The bme680_env Authors
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""BME680 I2C Driver - Temperature, pressure, humidity, and gas resistance."""

import random
import struct
import time


class FakeBME680Driver:
    """Fake driver generating random environmental data without I2C hardware."""

    def __init__(self, **kwargs):
        """Initialize fake driver (no hardware needed)."""

    def read_all(self):
        """Return (pressure_pa, temperature_c, humidity_pct, gas_ohms)."""
        pressure = 101325.0 + random.gauss(0.0, 50.0)
        temperature = 25.0 + random.gauss(0.0, 0.5)
        humidity = 50.0 + random.gauss(0.0, 5.0)
        gas_resistance = 120000.0 + random.gauss(0.0, 20000.0)
        return pressure, temperature, humidity, gas_resistance

    def chip_id(self) -> int:
        """Return fake chip ID."""
        return 0x61

    def close(self):
        """No-op close."""


class BME680Driver:
    """Low-level I2C driver for Bosch BME680 (datasheet BST-BME680-DS001)."""

    # ── Register Map ─────────────────────────────────────────────
    REG_STATUS = 0x1D
    REG_PRESS_MSB = 0x1F
    REG_TEMP_MSB = 0x22
    REG_HUM_MSB = 0x25
    REG_GAS_MSB = 0x2A
    REG_GAS_LSB = 0x2B
    REG_RES_HEAT_VAL = 0x00
    REG_RES_HEAT_RANGE = 0x02
    REG_RANGE_SW_ERR = 0x04
    REG_RES_HEAT_0 = 0x5A
    REG_GAS_WAIT_0 = 0x64
    REG_CTRL_GAS_0 = 0x70
    REG_CTRL_GAS_1 = 0x71
    REG_CTRL_HUM = 0x72
    REG_CTRL_MEAS = 0x74
    REG_CONFIG = 0x75
    REG_CHIP_ID = 0xD0
    REG_RESET = 0xE0

    # Calibration register blocks
    REG_COEFF1 = 0x89  # 25 bytes (0x89-0xA1)
    REG_COEFF2 = 0xE1  # 14 bytes (0xE1-0xEE)

    # Gas range lookup tables (from Bosch API)
    _GAS_CONST1 = [
        1.0, 1.0, 1.0, 1.0, 1.0, 0.99, 1.0, 0.992,
        1.0, 1.0, 0.998, 0.995, 1.0, 0.99, 1.0, 1.0,
    ]
    _GAS_CONST2 = [
        8000000.0, 4000000.0, 2000000.0, 1000000.0,
        499500.4995, 248262.1648, 125000.0, 63004.03226,
        31281.28128, 15625.0, 7812.5, 3906.25,
        1953.125, 976.5625, 488.28125, 244.140625,
    ]

    def __init__(self, bus: int = 1, address: int = 0x76,
                 pressure_oversampling: int = 5,
                 temperature_oversampling: int = 2,
                 humidity_oversampling: int = 1,
                 iir_filter: int = 4,
                 gas_heater_temp: int = 320,
                 gas_heater_duration: int = 150):
        """Initialize BME680 driver on the given I2C bus and address."""
        from smbus2 import SMBus

        self.address = address
        self.bus = SMBus(bus)
        self._t_fine = 0.0
        self._amb_temp = 25.0

        self._read_calibration()
        self._configure(
            pressure_oversampling, temperature_oversampling,
            humidity_oversampling, iir_filter,
            gas_heater_temp, gas_heater_duration)

    # ── Calibration ──────────────────────────────────────────────
    def _read_calibration(self):
        """Read factory calibration coefficients from two register blocks."""
        c1 = bytes(self.bus.read_i2c_block_data(
            self.address, self.REG_COEFF1, 25))
        c2 = bytes(self.bus.read_i2c_block_data(
            self.address, self.REG_COEFF2, 14))

        # Temperature
        self.par_t1 = struct.unpack_from('<H', c2, 8)[0]
        self.par_t2 = struct.unpack_from('<h', c1, 1)[0]
        self.par_t3 = struct.unpack_from('<b', c1, 3)[0]

        # Pressure
        self.par_p1 = struct.unpack_from('<H', c1, 5)[0]
        self.par_p2 = struct.unpack_from('<h', c1, 7)[0]
        self.par_p3 = struct.unpack_from('<b', c1, 9)[0]
        self.par_p4 = struct.unpack_from('<h', c1, 11)[0]
        self.par_p5 = struct.unpack_from('<h', c1, 13)[0]
        self.par_p6 = struct.unpack_from('<b', c1, 16)[0]
        self.par_p7 = struct.unpack_from('<b', c1, 15)[0]
        self.par_p8 = struct.unpack_from('<h', c1, 19)[0]
        self.par_p9 = struct.unpack_from('<h', c1, 21)[0]
        self.par_p10 = c1[23]

        # Humidity
        self.par_h1 = (c2[2] << 4) | (c2[1] & 0x0F)
        self.par_h2 = (c2[0] << 4) | ((c2[1] >> 4) & 0x0F)
        self.par_h3 = struct.unpack_from('<b', c2, 3)[0]
        self.par_h4 = struct.unpack_from('<b', c2, 4)[0]
        self.par_h5 = struct.unpack_from('<b', c2, 5)[0]
        self.par_h6 = c2[6]
        self.par_h7 = struct.unpack_from('<b', c2, 7)[0]

        # Gas
        self.par_g1 = struct.unpack_from('<b', c2, 12)[0]
        self.par_g2 = struct.unpack_from('<h', c2, 10)[0]
        self.par_g3 = struct.unpack_from('<b', c2, 13)[0]

        # Additional gas calibration registers
        self.res_heat_range = (
            self.bus.read_byte_data(self.address, self.REG_RES_HEAT_RANGE)
            >> 4) & 0x03
        self.res_heat_val = struct.unpack(
            '<b', bytes([self.bus.read_byte_data(
                self.address, self.REG_RES_HEAT_VAL)]))[0]
        raw_sw = self.bus.read_byte_data(self.address, self.REG_RANGE_SW_ERR)
        self.range_sw_err = struct.unpack('<b', bytes([raw_sw]))[0] >> 4

    # ── Configuration ────────────────────────────────────────────
    def _configure(self, press_os, temp_os, hum_os, iir_filter,
                   heater_temp, heater_dur):
        """Configure oversampling, filter, and gas heater."""
        # Soft reset
        self.bus.write_byte_data(self.address, self.REG_RESET, 0xB6)
        time.sleep(0.05)

        # IIR filter
        self.bus.write_byte_data(
            self.address, self.REG_CONFIG, (iir_filter & 0x07) << 2)

        # Humidity oversampling (must be written before ctrl_meas)
        self.bus.write_byte_data(
            self.address, self.REG_CTRL_HUM, hum_os & 0x07)

        # Store ctrl_meas value for forced mode trigger
        self._ctrl_meas = ((temp_os & 0x07) << 5) | ((press_os & 0x07) << 2)

        # Gas heater configuration
        self._set_gas_heater(heater_temp, heater_dur)

        # Enable gas measurement: run_gas=1, nb_conv=0 (use heater profile 0)
        self.bus.write_byte_data(self.address, self.REG_CTRL_GAS_1, 0x10)

    def _set_gas_heater(self, target_temp, duration_ms):
        """Calculate and set heater resistance and wait time."""
        # Heater resistance target
        var1 = (self.par_g1 / 16.0) + 49.0
        var2 = ((self.par_g2 / 32768.0) * 0.0005) + 0.00235
        var3 = self.par_g3 / 1024.0
        var4 = var1 * (1.0 + (var2 * target_temp))
        var5 = var4 + (var3 * self._amb_temp)
        rhr = 4.0 / (4.0 + self.res_heat_range)
        rhv = 1.0 / (1.0 + self.res_heat_val * 0.002)
        res_heat = int(3.4 * ((var5 * rhr * rhv) - 25))
        self.bus.write_byte_data(
            self.address, self.REG_RES_HEAT_0, res_heat & 0xFF)

        # Gas wait time (duration in ms, encoded as multiplication factor)
        if duration_ms >= 4032:
            gas_wait = 0xFF
        else:
            factor = 0
            dur = duration_ms
            while dur > 63:
                dur //= 4
                factor += 1
            gas_wait = (dur & 0x3F) | (factor << 6)
        self.bus.write_byte_data(self.address, self.REG_GAS_WAIT_0, gas_wait)

    # ── Trigger forced mode and read ─────────────────────────────
    def _trigger_and_wait(self):
        """Trigger forced mode measurement and wait for completion."""
        self.bus.write_byte_data(
            self.address, self.REG_CTRL_MEAS, self._ctrl_meas | 0x01)

        for _ in range(50):
            time.sleep(0.02)
            status = self.bus.read_byte_data(self.address, self.REG_STATUS)
            if status & 0x80:  # new_data_0 bit
                return
        raise OSError('BME680 measurement timeout')

    def _read_raw(self):
        """Read raw ADC values for pressure, temperature, humidity, and gas."""
        self._trigger_and_wait()

        buf = bytes(self.bus.read_i2c_block_data(
            self.address, self.REG_PRESS_MSB, 15))

        # Pressure: 0x1F-0x21 (20-bit)
        adc_P = ((buf[0] << 16) | (buf[1] << 8) | buf[2]) >> 4
        # Temperature: 0x22-0x24 (20-bit)
        adc_T = ((buf[3] << 16) | (buf[4] << 8) | buf[5]) >> 4
        # Humidity: 0x25-0x26 (16-bit)
        adc_H = (buf[6] << 8) | buf[7]
        # Gas: 0x2A-0x2B
        gas_adc = (buf[11] << 2) | ((buf[12] >> 6) & 0x03)
        gas_range = buf[12] & 0x0F
        gas_valid = bool(buf[12] & 0x20)
        heat_stab = bool(buf[12] & 0x10)

        return adc_P, adc_T, adc_H, gas_adc, gas_range, gas_valid, heat_stab

    # ── Compensation (datasheet Section 3.3) ─────────────────────
    def _compensate_temperature(self, adc_T):
        """Return compensated temperature in degrees Celsius."""
        var1 = (adc_T / 16384.0 - self.par_t1 / 1024.0) * self.par_t2
        var2 = ((adc_T / 131072.0 - self.par_t1 / 8192.0) ** 2) \
            * self.par_t3 * 16.0
        self._t_fine = var1 + var2
        temp = self._t_fine / 5120.0
        self._amb_temp = temp
        return temp

    def _compensate_pressure(self, adc_P):
        """Return compensated pressure in Pa."""
        var1 = self._t_fine / 2.0 - 64000.0
        var2 = var1 * var1 * self.par_p6 / 131072.0
        var2 = var2 + var1 * self.par_p5 * 2.0
        var2 = var2 / 4.0 + self.par_p4 * 65536.0
        var1 = (self.par_p3 * var1 * var1 / 16384.0
                + self.par_p2 * var1) / 524288.0
        var1 = (1.0 + var1 / 32768.0) * self.par_p1
        if var1 == 0.0:
            return 0.0
        pressure = 1048576.0 - adc_P
        pressure = (pressure - var2 / 4096.0) * 6250.0 / var1
        var1 = self.par_p9 * pressure * pressure / 2147483648.0
        var2 = pressure * self.par_p8 / 32768.0
        var3 = (pressure / 256.0) ** 3 * self.par_p10 / 131072.0
        pressure += (var1 + var2 + var3 + self.par_p7 * 128.0) / 16.0
        return pressure

    def _compensate_humidity(self, adc_H):
        """Return compensated relative humidity in %RH."""
        temp_comp = self._t_fine / 5120.0
        var1 = adc_H - (self.par_h1 * 16.0 + (self.par_h3 / 2.0) * temp_comp)
        var2 = var1 * (self.par_h2 / 262144.0
                       * (1.0 + self.par_h4 / 16384.0 * temp_comp
                          + self.par_h5 / 1048576.0 * temp_comp ** 2))
        var3 = self.par_h6 / 16384.0
        var4 = self.par_h7 / 2097152.0
        humidity = var2 + (var3 + var4 * temp_comp) * var2 * var2
        if humidity > 100.0:
            humidity = 100.0
        elif humidity < 0.0:
            humidity = 0.0
        return humidity

    def _calc_gas_resistance(self, gas_adc, gas_range):
        """Return gas resistance in Ohms from ADC value and range."""
        var1 = (1340.0 + 5.0 * self.range_sw_err) \
            * self._GAS_CONST1[gas_range]
        gas_res = var1 * self._GAS_CONST2[gas_range] \
            / (gas_adc - 512.0 + var1)
        return gas_res

    # ── Public API ────────────────────────────────────────────────
    def read_all(self):
        """Read pressure (Pa), temperature (C), humidity (%RH), gas (Ohms)."""
        adc_P, adc_T, adc_H, gas_adc, gas_range, gas_valid, _ = \
            self._read_raw()
        temperature = self._compensate_temperature(adc_T)
        pressure = self._compensate_pressure(adc_P)
        humidity = self._compensate_humidity(adc_H)
        gas_resistance = 0.0
        if gas_valid and gas_adc != 0:
            gas_resistance = self._calc_gas_resistance(gas_adc, gas_range)
        return pressure, temperature, humidity, gas_resistance

    def chip_id(self) -> int:
        """Read CHIP_ID register (should return 0x61 for BME680)."""
        return self.bus.read_byte_data(self.address, self.REG_CHIP_ID)

    def close(self):
        """Put device in sleep mode and close the I2C bus."""
        try:
            self.bus.write_byte_data(self.address, self.REG_CTRL_MEAS, 0x00)
        except OSError:
            pass
        self.bus.close()
