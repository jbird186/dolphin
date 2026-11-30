`ADC_CHANNEL_6` corresponds to the physical D34 pin on most ESP32's.

Set `INJECT_SERIAL = 1` in the `.ino` file to enable the data analysis testing mode. Data injection command for testing mode: `python inject.py ./data/attack/scope_17.csv --port /dev/ttyUSB0 --column Volt --time-column second --all-windows --set prominence_db=8`