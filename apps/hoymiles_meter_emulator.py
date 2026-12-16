"""
SDM630 Modbus TCP -> Hoymiles Meter-1T-G3 register emulator.

Tested API target: pymodbus 3.8.54

Source:
    Eastron SDM630, FC04 input registers, IEEE-754 float32

Emulated device:
    Hoymiles Meter-1T-G3, FC03 holding registers
    Measurements: float32, two 16-bit registers
    Energy:       float64, four 16-bit registers

Run on an isolated/trusted LAN only.
"""

import appdaemon.plugins.dummy.dummyapi as dummy

import asyncio
import threading
import math
import struct
import logging

from pymodbus.client import ModbusTcpClient
from pymodbus.simulator import SimData, SimDevice, DataType
from pymodbus.server import ModbusTcpServer

# ------------------------------------------------------------
# Configuration
# ------------------------------------------------------------

SDM_HOST = "10.19.65.31"
SDM_PORT = 502
SDM_DEVICE_ID = 1

# Address and unit ID exposed by this emulator.
SERVER_HOST = "0.0.0.0"
SERVER_PORT = 502

HOYMILES_DEVICE_ID = 2

# the "translated" values from SDM
# SDM_DEVICE_ID_PROXY = None
SDM_DEVICE_ID_PROXY = 3

POLL_INTERVAL = 2.0
# POLL_INTERVAL = None
RECONNECT_INTERVAL = 300 # seconds until the SDM session will disconnect and reconnect
REQUEST_TIMEOUT = 5
REQUEST_RETRIES = 2

# SINGLE_PHASE = None # emulate a 3 phase meter
# SINGLE_PHASE = 1 # use phase A/1 as single phase source
# SINGLE_PHASE = 2 # use phase B/2 as single phase source
# SINGLE_PHASE = 3 # use phase C/3 as single phase source
SINGLE_PHASE = 1
# SINGLE_PHASE = None

# Allocate enough memory to cover register address 0x304F.
REGISTER_COUNT = 0x3100

REGISTER_FN = 3 

# addresses
ADDR_L1_VOLTAGE = 0x2100
ADDR_L2_VOLTAGE = 0x2102
ADDR_L3_VOLTAGE = 0x2104

ADDR_L1_CURRENT = 0x210c
ADDR_L2_CURRENT = 0x210e
ADDR_L3_CURRENT = 0x2110
ADDR_CURRENT_LN = 0x2112

ADDR_L1_POWER_ACTIVE = 0x2114
ADDR_L2_POWER_ACTIVE = 0x2116
ADDR_L3_POWER_ACTIVE = 0x2118
ADDR_TOTAL_POWER_ACTIVE = 0x211a

ADDR_L1_POWER_REACTIVE = 0x211c
ADDR_L2_POWER_REACTIVE = 0x211e
ADDR_L3_POWER_REACTIVE = 0x2120
ADDR_TOTAL_POWER_REACTIVE = 0x2122

ADDR_L1_POWER_APPARENT = 0x2124
ADDR_L2_POWER_APPARENT = 0x2126
ADDR_L3_POWER_APPARENT = 0x2128
ADDR_TOTAL_POWER_APPARENT = 0x212a

ADDR_L1_POWER_FACTOR = 0x212c
ADDR_L2_POWER_FACTOR = 0x212e
ADDR_L3_POWER_FACTOR = 0x2130
ADDR_TOTAL_POWER_FACTOR = 0x2132

ADDR_TOTAL_ENERGY_ACTIVE = 0x3000
ADDR_IMPORT_ENERGY_ACTIVE = 0x3004
ADDR_EXPORT_ENERGY_ACTIVE = 0x3008
ADDR_TOTAL_ENERGY_REACTIVE = 0x300c
ADDR_IMPORT_ENERGY_REACTIVE = 0x3010
ADDR_EXPORT_ENERGY_REACTIVE = 0x3014
ADDR_TOTAL_ENERGY_APPARENT = 0x3018
ADDR_L1_ENERGY_ACTIVE = 0x301c
ADDR_L1_IMPORT_ENERGY_ACTIVE = 0x3020
ADDR_L1_EXPORT_ENERGY_ACTIVE = 0x3024
ADDR_L1_ENERGY_REACTIVE =  0x3028
ADDR_L1_IMPORT_ENERGY_REACTIVE = 0x302c
ADDR_L1_EXPORT_ENERGY_REACTIVE = 0x3030
ADDR_L2_ENERGY_ACTIVE = 0x3034
ADDR_L2_IMPORT_ENERGY_ACTIVE = 0x3038
ADDR_L2_EXPORT_ENERGY_ACTIVE = 0x303c
ADDR_L2_ENERGY_REACTIVE = 0x3040
ADDR_L2_IMPORT_ENERGY_REACTIVE = 0x3044
ADDR_L2_EXPORT_ENERGY_REACTIVE = 0x3048
ADDR_L3_ENERGY_ACTIVE = 0x304c
ADDR_L3_IMPORT_ENERGY_ACTIVE = 0x3050
ADDR_L3_EXPORT_ENERGY_ACTIVE = 0x3054
ADDR_L3_ENERGY_REACTIVE = 0x3058
ADDR_L3_IMPORT_ENERGY_REACTIVE = 0x305c
ADDR_L3_EXPORT_ENERGY_REACTIVE = 0x3060

# ------------------------------------------------------------
# SDM630 -> Hoymiles register mapping
#
# SDM630 addresses are zero-based PDU addresses.
# Each source value is a float32 in two FC04 registers.
# Each destination value is a float32 in two FC03 registers.
# ------------------------------------------------------------

FLOAT_MAP = {
    # name: l1_voltage / HMeter: Phase A voltage [V] Float / SDM630: L1 Voltage [V]
    ADDR_L1_VOLTAGE: 0x0, # 8448: 0
    # name: l2_voltage / HMeter: Phase B voltage [V] Float / SDM630: L2 Voltage [V]
    ADDR_L2_VOLTAGE: 0x2,
    # name: l3_voltage / HMeter: Phase C voltage [V] Float / SDM630: L3 Voltage [V]
    ADDR_L3_VOLTAGE: 0x4,
    # name: l12_voltage / HMeter: AB-Line voltage [V] Float / SDM630: L1-L2 Voltage [V]
    0x2106: 0xc8,
    # name: l23_voltage / HMeter: BC-Line voltage [V] Float / SDM630: L2-L3 Voltage [V]
    0x2108: 0xca,
    # name: l31_voltage / HMeter: CA-Line voltage [V] Float / SDM630: L3-L1 Voltage [V]
    0x210A: 0xcc,
    # name: l1_current / HMeter: Phase A current [A] Float / SDM630: L1 Current [A]
    ADDR_L1_CURRENT: 0x6,
    # name: l2_current / HMeter: Phase B current [A] Float / SDM630: L2 Current [A]
    ADDR_L2_CURRENT: 0x8,
    # name: l3_current / HMeter: Phase C current [A] Float / SDM630: L3 Current [A]
    ADDR_L3_CURRENT: 0xa,
    # name: current_ln / HMeter: Phase N current [A] Float / SDM630: L-N Current [A]
    ADDR_CURRENT_LN: 0x2e,
    # name: l1_power_active / HMeter: Phase A active power [W] Float / SDM630: L1 Power (Active) [W]
    ADDR_L1_POWER_ACTIVE: 0xc,
    # name: l2_power_active / HMeter: Phase B active power [W] Float / SDM630: L2 Power (Active) [W]
    ADDR_L2_POWER_ACTIVE: 0xe,
    # name: l3_power_active / HMeter: Phase C active power [W] Float / SDM630: L3 Power (Active) [W]
    ADDR_L3_POWER_ACTIVE: 0x10,
    # name: total_power_active / HMeter: Total active power [W] Float / SDM630: Total Power (Active) [W]
    ADDR_TOTAL_POWER_ACTIVE: 0x34,
    # name: l1_power_reactive / HMeter: Phase A reactive power [Var] Float / SDM630: L1 Power (Reactive) [VAr]
    ADDR_L1_POWER_REACTIVE: 0x18,
    # name: l2_power_reactive / HMeter: Phase B reactive power [Var] Float / SDM630: L2 Power (Reactive) [VAr]
    ADDR_L2_POWER_REACTIVE: 0x1a,
    # name: l3_power_reactive / HMeter: Phase C reactive power [Var] Float / SDM630: L3 Power (Reactive) [VAr]
    ADDR_L3_POWER_REACTIVE: 0x1c,
    # name: total_power_reactive / HMeter: Total reactive power [Var] Float / SDM630: Total Power (Reactive) [VAr]
    ADDR_TOTAL_POWER_REACTIVE: 0x3c,
    # name: l1_power_apparent / HMeter: Phase A apparent power [VA] Float / SDM630: L1 Power (Apparent) [VA]
    ADDR_L1_POWER_APPARENT: 0x12,
    # name: l2_power_apparent / HMeter: Phase B apparent power [VA] Float / SDM630: L2 Power (Apparent) [VA]
    ADDR_L2_POWER_APPARENT: 0x14,
    # name: l3_power_apparent / HMeter: Phase C apparent power [VA] Float / SDM630: L3 Power (Apparent) [VA]
    ADDR_L3_POWER_APPARENT: 0x16,
    # name: total_power_apparent / HMeter: Total apparent power [VA] Float / SDM630: Total Power (Apparent) [VA]
    ADDR_TOTAL_POWER_APPARENT: 0x38,
    # name: l1_power_factor / HMeter: Phase A power factor [/] Float / SDM630: L1 Power Factor (1) [/]
    ADDR_L1_POWER_FACTOR: 0x1e,
    # name: l2_power_factor / HMeter: Phase B power factor [/] Float / SDM630: L2 Power Factor (1) [/]
    ADDR_L2_POWER_FACTOR: 0x20,
    # name: l3_power_factor / HMeter: Phase C power factor [/] Float / SDM630: L3 Power Factor (1) [/]
    ADDR_L3_POWER_FACTOR: 0x22,
    # name: total_power_factor / HMeter: Total power factor [/] Float / SDM630: Total Power Factor (1) [/]
    ADDR_TOTAL_POWER_FACTOR: 0x3e,
    # name: frequency / HMeter: Frequency [Hz] Float / SDM630: Frequency [Hz]
    0x2134: 0x46, # 8500:
}

DOUBLE_MAP = {
    # name: total_energy_active / HMeter: Active electric energy [kWh] Double / SDM630: Total Energy (Active) (3) [kWh]
    ADDR_TOTAL_ENERGY_ACTIVE: 0x156, # 12228:
    # name: import_energy_active / HMeter: Forward active electric energy [kWh] Double / SDM630: Imported Energy (Active) [kWh]
    ADDR_IMPORT_ENERGY_ACTIVE: 0x48,
    # name: export_energy_active / HMeter: Reverse active electric energy [kWh] Double / SDM630: Exported Energy (Active) [kWh]
    ADDR_EXPORT_ENERGY_ACTIVE: 0x4a,
    # name: total_energy_reactive / HMeter: Reactive electric energy [kVarh] Double / SDM630: Total Energy (Reactive) (3) [kVArh]
    ADDR_TOTAL_ENERGY_REACTIVE: 0x158,
    # name: import_energy_reactive / HMeter: Forward reactive electric energy [kVarh] Double / SDM630: Imported Energy (Reactive) [kVArh]
    ADDR_IMPORT_ENERGY_REACTIVE: 0x4c,
    # name: export_energy_reactive / HMeter: Reverse reactive electric energy [kVarh] Double / SDM630: Exported Energy (Reactive) [kVArh]
    ADDR_EXPORT_ENERGY_REACTIVE: 0x4e,
    # name: total_energy_apparent / HMeter: Apparent electric energy [kVAh] Double / SDM630: Total Energy (Apparent) [kVAh]
    ADDR_TOTAL_ENERGY_APPARENT: 0x50,
    # name: l1_energy_active / HMeter: Active electric energy of phase A [kWh] Double / SDM630: L1 Total Energy (Active) [kWh]
    ADDR_L1_ENERGY_ACTIVE: 0x166,
    # name: l1_import_energy_active / HMeter: Forward active electric energy of phase A [kWh] Double / SDM630: L1 Import Energy (Active) [kWh]
    ADDR_L1_IMPORT_ENERGY_ACTIVE: 0x15a,
    # name: l1_export_energy_active / HMeter: Reverse active electric energy of phase A [kWh] Double / SDM630: L1 Export Energy (Active) [kWh]
    ADDR_L1_EXPORT_ENERGY_ACTIVE: 0x160,
    # name: l1_energy_reactive / HMeter: Reactive electric energy of phase A [kVarh] Double / SDM630: L1 Total Energy (Reactive) (3) [kVArh]
    ADDR_L1_ENERGY_REACTIVE: 0x178,
    # name: l1_import_energy_reactive / HMeter: Forward reactive electric energy of phase A [kVarh] Double / SDM630: L1 Import Energy (Reactive) [kVArh]
    ADDR_L1_IMPORT_ENERGY_REACTIVE: 0x16c,
    # name: l1_export_energy_reactive / HMeter: Reverse reactive electric energy of phase A [kVarh] Double / SDM630: L1 Export Energy (Reactive) [kVArh]
    ADDR_L1_EXPORT_ENERGY_REACTIVE: 0x172,
    # name: l2_energy_active / HMeter: Active electric energy of phase B [kWh] Double / SDM630: L2 Total Energy (Active) [kWh]
    ADDR_L2_ENERGY_ACTIVE: 0x168,
    # name: l2_import_energy_active / HMeter: Forward active electric energy of phase B [kWh] Double / SDM630: L2 Import Energy (Active) [kWh]
    ADDR_L2_IMPORT_ENERGY_ACTIVE: 0x15c,
    # name: l2_export_energy_active / HMeter: Reverse active electric energy of phase B [kWh] Double / SDM630: L2 Export Energy (Active) [kWh]
    ADDR_L2_EXPORT_ENERGY_ACTIVE: 0x162,
    # name: l2_energy_reactive / HMeter: Reactive electric energy of phase B [kVarh] Double / SDM630: L2 Total Energy (Reactive) (3) [kVArh]
    ADDR_L2_ENERGY_REACTIVE: 0x17a,
    # name: l2_import_energy_reactive / HMeter: Forward reactive electric energy of phase B [kVarh] Double / SDM630: L2 Import Energy (Reactive) [kVArh]
    ADDR_L2_IMPORT_ENERGY_REACTIVE: 0x16e,
    # name: l2_export_energy_reactive / HMeter: Reverse reactive electric energy of phase B [kVarh] Double / SDM630: L2 Export Energy (Reactive) [kVArh]
    ADDR_L2_EXPORT_ENERGY_REACTIVE: 0x174,
    # name: l3_energy_active / HMeter: Active electric energy of phase C [kWh] Double / SDM630: L3 Total Energy (Active) [kWh]
    ADDR_L3_ENERGY_ACTIVE: 0x16a,
    # name: l3_import_energy_active / HMeter: Forward active electric energy of phase C [kWh] Double / SDM630: L3 Import Energy (Active) [kWh]
    ADDR_L3_IMPORT_ENERGY_ACTIVE: 0x15e,
    # name: l3_export_energy_active / HMeter: Reverse active electric energy of phase C [kWh] Double / SDM630: L3 Export Energy (Active) [kWh]
    ADDR_L3_EXPORT_ENERGY_ACTIVE: 0x164,
    # name: l3_energy_reactive / HMeter: Reactive electric energy of phase C [kVarh] Double / SDM630: L3 Total Energy (Reactive) (3) [kVArh]
    ADDR_L3_ENERGY_REACTIVE: 0x17c,
    # name: l3_import_energy_reactive / HMeter: Forward reactive electric energy of phase C [kVarh] Double / SDM630: L3 Import Energy (Reactive) [kVArh]
    ADDR_L3_IMPORT_ENERGY_REACTIVE: 0x170,
    # name: l3_export_energy_reactive / HMeter: Reverse reactive electric energy of phase C [kVarh] Double / SDM630: L3 Export Energy (Reactive) [kVArh]
    ADDR_L3_EXPORT_ENERGY_REACTIVE: 0x176, # 12384:
}

FLOAT_MAP_HOYMILES_MIN = 999999;
FLOAT_MAP_HOYMILES_MAX = -1;
FLOAT_MAP_SDM_MIN = 999999;
FLOAT_MAP_SDM_MAX = -1;
for k, v in FLOAT_MAP.items():
    if FLOAT_MAP_HOYMILES_MIN > k:
        FLOAT_MAP_HOYMILES_MIN = k
    if FLOAT_MAP_HOYMILES_MAX < k:
        FLOAT_MAP_HOYMILES_MAX = k
    if FLOAT_MAP_SDM_MIN > v:
        FLOAT_MAP_SDM_MIN = v
    if FLOAT_MAP_SDM_MAX < v:
        FLOAT_MAP_SDM_MAX = v
for k, v in DOUBLE_MAP.items():
    if v != None:
        if FLOAT_MAP_HOYMILES_MIN > k:
            FLOAT_MAP_HOYMILES_MIN = k
        if FLOAT_MAP_HOYMILES_MAX < k:
            FLOAT_MAP_HOYMILES_MAX = k
        if v != None and FLOAT_MAP_SDM_MIN > v:
            FLOAT_MAP_SDM_MIN = v
        if v != None and FLOAT_MAP_SDM_MAX < v:
            FLOAT_MAP_SDM_MAX = v

FLOAT_MAP_HOYMILES_MAX += 4
FLOAT_MAP_HOYMILES_LEN = FLOAT_MAP_HOYMILES_MAX - FLOAT_MAP_HOYMILES_MIN

FLOAT_MAP_SDM_MAX = max(FLOAT_MAP_SDM_MAX, 0x017c)
FLOAT_MAP_SDM_MAX += 4
FLOAT_MAP_SDM_LEN = FLOAT_MAP_SDM_MAX - FLOAT_MAP_SDM_MIN

# ------------------------------------------------------------
# Logging
# ------------------------------------------------------------

# FORMAT = ('%(asctime)-15s %(threadName)-15s %(levelname)-8s %(module)-15s:%(lineno)-8s %(message)s')
# logging.basicConfig(format=FORMAT)
# log = logging.getLogger()
# log.setLevel(logging.DEBUG)

class HoymilesMeterEmulator(dummy.Dummy):

    # ------------------------------------------------------------
    # Data encoding
    # ------------------------------------------------------------

    def float32_to_registers(self, value):
        """IEEE-754 float32, high word first."""
        raw = struct.pack(">f", float(value))
        return list(struct.unpack(">HH", raw))

    def float64_to_registers(self, value):
        """IEEE-754 float64, high word first."""
        raw = struct.pack(">d", float(value))
        return list(struct.unpack(">HHHH", raw))

    def read_float32(self, device_id, address):
        """Read one SDM630 measurement using FC04."""
        if self.sdm_cache != None:
            value = self.client.convert_from_registers(self.sdm_cache[address-self.sdm_cache_offset:address-self.sdm_cache_offset+2], self.client.DATATYPE.FLOAT32)
        else:
            response = self.client.read_input_registers(
                address = address, count = 2, device_id = device_id)
            if response.isError():
                raise IOError(
                    f"SDM630 FC04 error at address 0x{address:04X}: "
                    f"{response}")
            raw = struct.pack(">HH", *response.registers)
            value = struct.unpack(">f", raw)[0]
        if not math.isfinite(value):
            raise ValueError(
                f"Invalid SDM630 float at 0x{address:04X}: {value}")
        return value

    # --------------------------------------------------
    # Publish data to server datastore
    # --------------------------------------------------

    def server_update_registers(self, device_id, function_code, address, values):
        if self.server_loop is None or self.server is None:
            raise RuntimeError("Modbus server not initialized")
        # Schedule the datastore update on the server event loop.
        future = asyncio.run_coroutine_threadsafe(
            self.server.async_setValues(device_id, function_code, address, values),
            self.server_loop)
        # Wait only for the local datastore update,
        # never for a WLAN Modbus operation.
        future.result(timeout=3)
    
    def set_float32(self, device_id, address, value):
        """Publish one float32 measurement in holding registers."""
        # DEVICES.setValues(3, address, float32_to_registers(value))
        self.server_update_registers(device_id, REGISTER_FN, address, self.float32_to_registers(value))

    def set_float64(self, device_id, address, value):
        """Publish one float64 energy value in holding registers."""
        # DEVICES.setValues(3, address, float64_to_registers(value))
        self.server_update_registers(device_id, REGISTER_FN, address, self.float64_to_registers(value))

    def set_integer(self, device_id, address, value):
        # DEVICES.setValues(3, address, [value & 0xFFFF])
        self.server_update_registers(device_id, REGISTER_FN, address, [value & 0xFFFF])

    # --------------------------------------------------
    # Independent Modbus client polling thread
    # --------------------------------------------------

    def client_thread_main(self):
        # Initialize Modbus client
        self.client = ModbusTcpClient(
            host = self.sdm_host, port = self.sdm_port,
            retries = REQUEST_RETRIES, timeout = REQUEST_TIMEOUT)
        self.reconnect_count = round(RECONNECT_INTERVAL / self.sdm_interval)
        self.connection_count = 0
        while not self.stop_event.is_set():
            wait_interval = self.sdm_interval
            try:
                # Establish connection when necessary.
                if not self.client.connected:
                    if not self.client.connect():
                        raise ConnectionError(
                            f"Cannot connect to WLAN smart meter at {self.sdm_host}:{self.sdm_port}")
                    self.logger.info(f"WLAN smart meter connected at {self.sdm_host}:{self.sdm_port} polling interval {self.sdm_interval} seconds")
                    # Identification / configuration registers.
                    # Slave address
                    self.set_integer(HOYMILES_DEVICE_ID, 0x0000, HOYMILES_DEVICE_ID)
                    # Slave address
                    self.set_integer(HOYMILES_DEVICE_ID, 0x1000, HOYMILES_DEVICE_ID)
                    # feature code is read from device_id 2
                    self.set_integer(HOYMILES_DEVICE_ID, 0x000B, 0xAC01)
                    # Assigned to phase L1
                    self.set_integer(HOYMILES_DEVICE_ID, 0xF008, 1)
                    # The phase sequence detection result of the first channel
                    self.set_integer(HOYMILES_DEVICE_ID, 0x000C, 0x0000)
                    # Start listening without blocking this coroutine.
                # Read all SDM630 registers blockwise:
                self.sdm_cache = []
                self.sdm_cache_offset = FLOAT_MAP_SDM_MIN
                start_address = self.sdm_cache_offset
                block_size = 80
                while start_address < FLOAT_MAP_SDM_MAX:
                    response = self.client.read_input_registers(
                        address = start_address,
                        count = block_size,
                        device_id = self.sdm_device_id
                    )
                    if response.isError():
                        raise IOError(
                            f"SDM630 FC04 error at address 0x{start_address:04X}: "
                            f"{response}")
                    self.sdm_cache = self.sdm_cache + response.registers
                    start_address += block_size
                # Read every measurement first; don't publish a partial snapshot.
                values_1_float = {}
                values_1_double = {}
                values_2_float = {}
                values_2_double = {}
                for dst, src in FLOAT_MAP.items():
                    if src != None:
                        v = self.read_float32(self.sdm_device_id, src)
                        values_2_float[src] = v
                        if dst != None:
                            values_1_float[dst] = v
                for dst, src in DOUBLE_MAP.items():
                    if src != None:
                        # SDM has only float, so read as float, not double
                        v = self.read_float32(self.sdm_device_id, src)
                        values_2_double[src] = v
                        if dst != None:
                            values_1_double[dst] = v
                # align values for single phase meter emulator
                if SINGLE_PHASE is not None:
                    l1_voltage = values_1_float[ADDR_L1_VOLTAGE]
                    l2_voltage = values_1_float[ADDR_L2_VOLTAGE]
                    l3_voltage = values_1_float[ADDR_L3_VOLTAGE]
                    l1_current = values_1_float[ADDR_L1_CURRENT]
                    l2_current = values_1_float[ADDR_L2_CURRENT]
                    l3_current = values_1_float[ADDR_L3_CURRENT]
                    l1_power_active = values_1_float[ADDR_L1_POWER_ACTIVE]
                    l2_power_active = values_1_float[ADDR_L2_POWER_ACTIVE]
                    l3_power_active = values_1_float[ADDR_L3_POWER_ACTIVE]
                    l123_power_active = l1_power_active + l2_power_active + l3_power_active
                    total_power_active = values_1_float[ADDR_TOTAL_POWER_ACTIVE]
                    l1_power_reactive = values_1_float[ADDR_L1_POWER_REACTIVE]
                    l2_power_reactive = values_1_float[ADDR_L2_POWER_REACTIVE]
                    l3_power_reactive = values_1_float[ADDR_L3_POWER_REACTIVE]
                    l123_power_reactive = l1_power_reactive + l2_power_reactive + l3_power_reactive
                    l1_power_apparent = values_1_float[ADDR_L1_POWER_APPARENT]
                    l2_power_apparent = values_1_float[ADDR_L2_POWER_APPARENT]
                    l3_power_apparent = values_1_float[ADDR_L3_POWER_APPARENT]
                    l123_power_apparent = l1_power_apparent + l2_power_apparent + l3_power_apparent
                    l1_power_factor = values_1_float[ADDR_L1_POWER_FACTOR]
                    l2_power_factor = values_1_float[ADDR_L2_POWER_FACTOR]
                    l3_power_factor = values_1_float[ADDR_L3_POWER_FACTOR]
                    total_power_factor = values_1_float[ADDR_TOTAL_POWER_FACTOR]
                    total_energy_active = values_1_double[ADDR_TOTAL_ENERGY_ACTIVE]
                    import_energy_active = values_1_double[ADDR_IMPORT_ENERGY_ACTIVE]
                    export_energy_active = values_1_double[ADDR_EXPORT_ENERGY_ACTIVE]
                    total_energy_reactive = values_1_double[ADDR_TOTAL_ENERGY_REACTIVE]
                    import_energy_reactive = values_1_double[ADDR_IMPORT_ENERGY_REACTIVE]
                    export_energy_reactive = values_1_double[ADDR_EXPORT_ENERGY_REACTIVE]
                    values_1_float[ADDR_L1_VOLTAGE] = 0.0
                    values_1_float[ADDR_L2_VOLTAGE] = 0.0
                    values_1_float[ADDR_L3_VOLTAGE] = 0.0
                    values_1_float[ADDR_L1_CURRENT] = 0.0
                    values_1_float[ADDR_L2_CURRENT] = 0.0
                    values_1_float[ADDR_L3_CURRENT] = 0.0
                    values_1_float[ADDR_CURRENT_LN] = 0.0
                    values_1_float[ADDR_L1_POWER_ACTIVE] = 0.0
                    values_1_float[ADDR_L2_POWER_ACTIVE] = 0.0
                    values_1_float[ADDR_L3_POWER_ACTIVE] = 0.0
                    values_1_float[ADDR_TOTAL_POWER_ACTIVE] = l123_power_active
                    values_1_float[ADDR_L1_POWER_REACTIVE] = 0.0
                    values_1_float[ADDR_L2_POWER_REACTIVE] = 0.0
                    values_1_float[ADDR_L3_POWER_REACTIVE] = 0.0
                    values_1_float[ADDR_TOTAL_POWER_REACTIVE] = l123_power_reactive
                    values_1_float[ADDR_L1_POWER_APPARENT] = 0.0
                    values_1_float[ADDR_L2_POWER_APPARENT] = 0.0
                    values_1_float[ADDR_L3_POWER_APPARENT] = 0.0
                    values_1_float[ADDR_TOTAL_POWER_APPARENT] = l123_power_apparent
                    values_1_float[ADDR_L1_POWER_FACTOR] = 0.0
                    values_1_float[ADDR_L2_POWER_FACTOR] = 0.0
                    values_1_float[ADDR_L3_POWER_FACTOR] = 0.0
                    values_1_double[ADDR_L1_ENERGY_ACTIVE] = 0.0
                    values_1_double[ADDR_L1_IMPORT_ENERGY_ACTIVE] = 0.0
                    values_1_double[ADDR_L1_EXPORT_ENERGY_ACTIVE] = 0.0
                    values_1_double[ADDR_L2_IMPORT_ENERGY_ACTIVE] = 0.0
                    values_1_double[ADDR_L2_EXPORT_ENERGY_ACTIVE] = 0.0
                    values_1_double[ADDR_L2_ENERGY_ACTIVE] = 0.0
                    values_1_double[ADDR_L3_IMPORT_ENERGY_ACTIVE] = 0.0
                    values_1_double[ADDR_L3_EXPORT_ENERGY_ACTIVE] = 0.0
                    values_1_double[ADDR_L3_ENERGY_ACTIVE] = 0.0
                    values_1_double[ADDR_L1_ENERGY_REACTIVE] = 0.0
                    values_1_double[ADDR_L1_IMPORT_ENERGY_REACTIVE] = 0.0
                    values_1_double[ADDR_L1_EXPORT_ENERGY_REACTIVE] = 0.0
                    values_1_double[ADDR_L2_IMPORT_ENERGY_REACTIVE] = 0.0
                    values_1_double[ADDR_L2_EXPORT_ENERGY_REACTIVE] = 0.0
                    values_1_double[ADDR_L2_ENERGY_REACTIVE] = 0.0
                    values_1_double[ADDR_L3_IMPORT_ENERGY_REACTIVE] = 0.0
                    values_1_double[ADDR_L3_EXPORT_ENERGY_REACTIVE] = 0.0
                    values_1_double[ADDR_L3_ENERGY_REACTIVE] = 0.0
                    if SINGLE_PHASE == 1:
                        values_1_float[ADDR_L1_VOLTAGE] = l1_voltage
                        values_1_float[ADDR_L1_CURRENT] = total_power_active / l1_voltage
                        values_1_float[ADDR_L1_POWER_ACTIVE] = l123_power_active
                        values_1_float[ADDR_L1_POWER_REACTIVE] = l123_power_reactive
                        values_1_float[ADDR_L1_POWER_APPARENT] = l123_power_apparent
                        values_1_float[ADDR_L1_POWER_FACTOR] = total_power_factor
                        values_1_double[ADDR_L1_ENERGY_ACTIVE] = total_energy_active
                        values_1_double[ADDR_L1_IMPORT_ENERGY_ACTIVE] = import_energy_active
                        values_1_double[ADDR_L1_EXPORT_ENERGY_ACTIVE] = export_energy_active
                        values_1_double[ADDR_L1_ENERGY_REACTIVE] = total_energy_reactive
                        values_1_double[ADDR_L1_IMPORT_ENERGY_REACTIVE] = import_energy_reactive
                        values_1_double[ADDR_L1_EXPORT_ENERGY_REACTIVE] = export_energy_reactive
                    elif SINGLE_PHASE == 2:
                        values_1_float[ADDR_L2_VOLTAGE] = l2_voltage
                        values_1_float[ADDR_L2_CURRENT] = total_power_active / l2_voltage
                        values_1_float[ADDR_L2_POWER_ACTIVE] = l123_power_active
                        values_1_float[ADDR_L2_POWER_REACTIVE] = l123_power_reactive
                        values_1_float[ADDR_L2_POWER_APPARENT] = l123_power_apparent
                        values_1_float[ADDR_L2_POWER_FACTOR] = total_power_factor
                        values_1_double[ADDR_L2_ENERGY_ACTIVE] = total_energy_active
                        values_1_double[ADDR_L2_IMPORT_ENERGY_ACTIVE] = import_energy_active
                        values_1_double[ADDR_L2_EXPORT_ENERGY_ACTIVE] = export_energy_active
                        values_1_double[ADDR_L2_ENERGY_REACTIVE] = total_energy_reactive
                        values_1_double[ADDR_L2_IMPORT_ENERGY_REACTIVE] = import_energy_reactive
                        values_1_double[ADDR_L2_EXPORT_ENERGY_REACTIVE] = export_energy_reactive
                    elif SINGLE_PHASE == 3:
                        values_1_float[ADDR_L3_VOLTAGE] = l3_voltage
                        values_1_float[ADDR_L3_CURRENT] = total_power_active / l3_voltage
                        values_1_float[ADDR_L3_POWER_ACTIVE] = l123_power_active
                        values_1_float[ADDR_L3_POWER_REACTIVE] = l123_power_reactive
                        values_1_float[ADDR_L3_POWER_APPARENT] = l123_power_apparent
                        values_1_float[ADDR_L3_POWER_FACTOR] = total_power_factor
                        values_1_double[ADDR_L3_ENERGY_ACTIVE] = total_energy_active
                        values_1_double[ADDR_L3_IMPORT_ENERGY_ACTIVE] = import_energy_active
                        values_1_double[ADDR_L3_EXPORT_ENERGY_ACTIVE] = export_energy_active
                        values_1_double[ADDR_L3_ENERGY_REACTIVE] = total_energy_reactive
                        values_1_double[ADDR_L3_IMPORT_ENERGY_REACTIVE] = import_energy_reactive
                        values_1_double[ADDR_L3_EXPORT_ENERGY_REACTIVE] = export_energy_reactive
                # Publish measurements.
                for address, value in values_1_float.items():
                    self.set_float32(HOYMILES_DEVICE_ID, address, value)
                for address, value in values_1_double.items():
                    self.set_float64(HOYMILES_DEVICE_ID, address, value)
                if SDM_DEVICE_ID_PROXY != None:
                    for address, value in values_2_float.items():
                        self.set_float32(SDM_DEVICE_ID_PROXY, address, value)
                    for address, value in values_2_double.items():
                        # SDM has only float, so write back as float, not double
                        self.set_float32(SDM_DEVICE_ID_PROXY, address, value)
                self.connection_count += 1
                if self.connection_count >= self.reconnect_count:
                    self.connection_count = 0
                    try:
                        self.client.close()
                    except Exception:
                        pass
                    wait_interval = REQUEST_TIMEOUT
                # self.logger.info(
                #     "Grid power: %.1f W | L1 %.1f V, L2 %.1f V, L3 %.1f V | Import %.3f kWh, export %.3f kWh",
                #     values_1_float[0x211A], values_1_float[0x2100], values_1_float[0x2102],
                #     values_1_float[0x2104], values_1_double[0x3004], values_1_double[0x3008])
                self.logger.debug("Smart meter data updated")
            except Exception as err:
                self.logger.warning(f"WLAN meter communication error: {err}")
                self.connection_count = 0
                # Close failed connection.
                try:
                    self.client.close()
                except Exception:
                    pass
                wait_interval = REQUEST_TIMEOUT
            # Wait without blocking AppDaemon.
            self.stop_event.wait(wait_interval)
        # Clean up client connection.
        self.client.close()
        self.logger.info("Modbus client thread stopped")
    
    # --------------------------------------------------
    # Modbus server thread
    # --------------------------------------------------
    
    async def server_async_main(self):
        simdata = [
            SimData(0, values=[0] * REGISTER_COUNT, datatype=DataType.REGISTERS),
            SimData(0xF000, values=[0] * 256, datatype=DataType.REGISTERS)
        ]
        devices = [
            SimDevice(id = HOYMILES_DEVICE_ID, simdata = simdata)
        ]
        if  SDM_DEVICE_ID_PROXY != None:
            devices += [ SimDevice(
                id = SDM_DEVICE_ID_PROXY,
                simdata = SimData(0, values=[0] * FLOAT_MAP_SDM_MAX, datatype=DataType.REGISTERS))]
        # This event loop belongs exclusively to the server thread.
        self.server_loop = asyncio.get_running_loop()
        self.server = ModbusTcpServer(
            context = devices, address = (self.server_host, self.server_port))
        # Start listening without blocking this coroutine.
        await self.server.serve_forever(background=True)
        self.server_ready.set()
        self.logger.info("Modbus TCP server is ready")
        # Keep the server alive until shutdown is requested.
        await self.server.serving
        
    def server_thread_main(self):
        try:
            asyncio.run(self.server_async_main())
        except Exception as err:
            self.server_error = err
            self.server_ready.set()
            self.logger.error(f"server_thread_main: Modbus server thread failed: {err}")


    def initialize(self):
        # Konfiguration aus der apps.yaml laden
        self.sdm_host = self.args.get("sdm_host", SDM_HOST)
        self.sdm_port = self.args.get("sdm_port", SDM_PORT)
        self.sdm_device_id = self.args.get("sdm_device_id", SDM_DEVICE_ID)
        self.server_host = self.args.get("server_host", SERVER_HOST)
        self.server_port = self.args.get("server_port", SERVER_PORT)
        self.sdm_interval = self.args.get("interval_seconds", POLL_INTERVAL)

        self.logger.info("Initializing smart meter emulator")
        self.stop_event = threading.Event()
        self.server_ready = threading.Event()
        self.server_error = None
        self.server = None
        self.server_loop = None
        
        # Start the Modbus server thread.
        self.server_thread = threading.Thread(
            target = self.server_thread_main, name = "ModbusServer", daemon = True)
        self.server_thread.start()
        # Wait until the server has successfully started.
        if not self.server_ready.wait(timeout = 10):
            self.logger.error("Modbus server startup timeout")
            return
        if self.server_error is not None:
            self.logger.error(f"Modbus server startup failed: "
                              f"{self.server_error}")
            return
        self.logger.info(f"Modbus server listening on "
                         f"{self.server_host}:{self.server_port}")
        # Start the independent client polling thread.
        self.client_thread = threading.Thread(
            target = self.client_thread_main, name = "ModbusClient", daemon=True)
        self.client_thread.start()
        self.logger.info("Smart meter emulator started")

    # --------------------------------------------------
    # AppDaemon shutdown
    # --------------------------------------------------

    def terminate(self):
        self.logger.info("Stopping smart meter emulator")
        self.stop_event.set()
        # Stop client polling first.
        if hasattr(self, "client_thread"):
            self.client_thread.join(timeout = 5)
        if self.client is not None and self.client.connected:
            try:
                self.client.close()
            except Exception:
                pass
        # Stop the server using its own event loop.
        if (self.server is not None
            and self.server_loop is not None
            and self.server_loop.is_running()):
            try:
                future = asyncio.run_coroutine_threadsafe(
                    self.server.shutdown(),
                    self.server_loop)
                future.result(timeout=5)
            except Exception as err:
                self.logger.warning(f"Error stopping Modbus server: {err}")
        if hasattr(self, "server_thread"):
            self.server_thread.join(timeout = 5)
        self.logger.info("Smart meter emulator stopped")
