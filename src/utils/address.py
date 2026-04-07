import pyvisa

def list_instrument_addresses():
    rm = pyvisa.ResourceManager()
    addresses = rm.list_resources()
    print("Found VISA instruments:")
    for addr in addresses:
        print(addr)

if __name__ == "__main__":
    list_instrument_addresses()
