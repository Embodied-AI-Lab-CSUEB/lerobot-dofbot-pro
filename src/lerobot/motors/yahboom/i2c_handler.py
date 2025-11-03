
# Default I2C configuration
DEFAULT_I2C_BUS = 7
DEFAULT_PROTOCOL_VERSION = 0


class I2CPortHandler:
    """I2C adapter for PortHandler interface."""
    
    def __init__(self, port: str):
        """Initialize I2C port handler.
        
        Args:
            port: I2C bus number as string (e.g., "7" for /dev/i2c-7)
        """
        # port should be I2C bus number as string (e.g., "7")
        self.i2c_bus_num = int(port) if port.isdigit() else DEFAULT_I2C_BUS
        self.is_open = False
        # Note: baudrate stored for compatibility with MotorsBus interface only
        # I2C does not use baudrate (uses clock speed instead)
        self.baudrate = 1_000_000  # Default value for compatibility
        self.port_name = port
        
    def openPort(self):  # noqa: N802
        """Open the I2C port."""
        self.is_open = True
        return True
        
    def closePort(self):  # noqa: N802
        """Close the I2C port."""
        self.is_open = False
        return True
        
    def clearPort(self):  # noqa: N802
        """Clear the I2C port (no-op for I2C)."""
        pass
        
    def setBaudRate(self, baudrate):  # noqa: N802
        """Set baudrate (no-op for I2C, stored for compatibility only)."""
        self.baudrate = baudrate
        
    def getBaudRate(self):  # noqa: N802
        """Get baudrate (returns stored value for compatibility)."""
        return self.baudrate
        
    def setPacketTimeoutMillis(self, msec):  # noqa: N802
        """Set packet timeout (no-op for I2C)."""
        pass


class I2CPacketHandler:
    """I2C adapter for PacketHandler interface."""
    
    COMM_SUCCESS = 0
    
    def __init__(self, protocol_version: int = DEFAULT_PROTOCOL_VERSION):
        """Initialize I2C packet handler.
        
        Args:
            protocol_version: Protocol version (default: 0)
        """
        self.protocol_version = protocol_version
        
    def ping(self, port_handler, id_):
        """Ping a device (no-op for I2C adapter).
        
        Returns:
            Tuple of (model_number, comm_result, error)
        """
        # For I2C, we can't really ping, but we can try to read a register
        # Return (model_number, comm_result, error)
        # Since we can't get model number via I2C easily, return a dummy model
        # This should be handled by the actual implementation
        return None, self.COMM_SUCCESS, 0
        
    def getTxRxResult(self, result):
        """Get transmission/reception result message."""
        if result == self.COMM_SUCCESS:
            return "Communication success"
        return f"Communication error: {result}"
        
    def getRxPacketError(self, error):
        """Get receive packet error message."""
        if error == 0:
            return "No error"
        return f"Packet error: {error}"
        
    def read1ByteTxRx(self, port_handler, id_, address):
        """Read 1 byte (no-op for I2C adapter)."""
        # Not used directly in I2C implementation
        return 0, self.COMM_SUCCESS, 0
        
    def read2ByteTxRx(self, port_handler, id_, address):
        """Read 2 bytes (no-op for I2C adapter)."""
        # Not used directly in I2C implementation
        return 0, self.COMM_SUCCESS, 0
        
    def writeTxRx(self, port_handler, id_, address, length, data):
        """Write data (no-op for I2C adapter)."""
        # Not used directly in I2C implementation
        return self.COMM_SUCCESS, 0


class I2CGroupSyncRead:
    """I2C adapter for GroupSyncRead interface."""
    
    def __init__(self, port_handler, packet_handler, start_address, data_length):
        """Initialize I2C group sync read.
        
        Args:
            port_handler: I2C port handler instance
            packet_handler: I2C packet handler instance
            start_address: Start address (not used for I2C)
            data_length: Data length (not used for I2C)
        """
        self.port = port_handler
        self.ph = packet_handler
        self.start_address = start_address
        self.data_length = data_length
        self.data_dict = {}
        self.param = []
        self.is_param_changed = False
        
    def clearParam(self):  # noqa: N802
        """Clear parameters."""
        self.param = []
        self.data_dict = {}
        self.is_param_changed = True
        
    def addParam(self, id_):  # noqa: N802
        """Add a motor ID to the sync read group."""
        if id_ not in self.param:
            self.param.append(id_)
            self.is_param_changed = True
            
    def removeParam(self, id_):  # noqa: N802
        """Remove a motor ID from the sync read group."""
        if id_ in self.param:
            self.param.remove(id_)
            self.is_param_changed = True
            
    def txRxPacket(self):  # noqa: N802
        """Transmit and receive packet (no-op for I2C adapter)."""
        # This will be implemented to actually read from I2C
        return self.ph.COMM_SUCCESS
        
    def isAvailable(self, id_, address, data_length):  # noqa: N802
        """Check if data is available for a motor ID."""
        return id_ in self.data_dict
        
    def getData(self, id_, address, data_length):  # noqa: N802
        """Get data for a motor ID."""
        return self.data_dict.get(id_, 0)


class I2CGroupSyncWrite:
    """I2C adapter for GroupSyncWrite interface."""
    
    def __init__(self, port_handler, packet_handler, start_address, data_length):
        """Initialize I2C group sync write.
        
        Args:
            port_handler: I2C port handler instance
            packet_handler: I2C packet handler instance
            start_address: Start address (not used for I2C)
            data_length: Data length (not used for I2C)
        """
        self.port = port_handler
        self.ph = packet_handler
        self.start_address = start_address
        self.data_length = data_length
        self.data_dict = {}
        self.param = []
        self.is_param_changed = False
        
    def clearParam(self):  # noqa: N802
        """Clear parameters."""
        self.param = []
        self.data_dict = {}
        self.is_param_changed = True
        
    def addParam(self, id_, data):  # noqa: N802
        """Add a motor ID and data to the sync write group."""
        self.data_dict[id_] = data
        if id_ not in self.param:
            self.param.append(id_)
        self.is_param_changed = True
        
    def changeParam(self, id_, data):  # noqa: N802
        """Change data for a motor ID in the sync write group."""
        self.data_dict[id_] = data
        self.is_param_changed = True
        
    def removeParam(self, id_):  # noqa: N802
        """Remove a motor ID from the sync write group."""
        if id_ in self.data_dict:
            del self.data_dict[id_]
        if id_ in self.param:
            self.param.remove(id_)
        self.is_param_changed = True
        
    def txPacket(self):  # noqa: N802
        """Transmit packet (no-op for I2C adapter)."""
        # This will be implemented to actually write to I2C
        return self.ph.COMM_SUCCESS

