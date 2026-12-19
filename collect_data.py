#1. Open Terminal -> New Terminal
#2. run "pip install pyserial pandas openpyxl" or "python -m pip install pyserial pandas openpyxl"
    #pyserial: communicate w/ ESP32 using USB
    #pandas: organize collected data
    #openpyxl: create excel .xlsx files
    
#3. Find ESP32 COM Port: 
    #On Windows:
        #1. Connect your ESP32 through USB.
        #2. Open Device Manager.
        #3. Expand Ports (COM & LPT).
        #4. Look for something like USB-SERIAL CH340 (COM5) or Silicon Labs CP210x (COM3).
        #Suppose your ESP32 is COM5.

        #You will put this in your Python script.

#4. Create a python file and write the code
#5. Run the python file in the VS Code terminal (python collect_data.py)
#6. After done recording, press CTRL+C in the terminal to stop. Excel file is created afterwards.
#7. Plot to identify patterns

import os
import serial
import csv
import time
import pandas as pd 
from datetime import datetime 

#ESP32 serial configuration
PORT = "COM4" #change port if needed 
BAUD_RATE = 115200

OUTPUT_FOLDER = "ECG_PPG_recordings"
os.makedirs(OUTPUT_FOLDER, exist_ok=True)
RUN_ID = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
#year, month, day, hour, min, sec

CSV_FILE = os.path.join(OUTPUT_FOLDER, f"ECG_PPG_{RUN_ID}.csv")
EXCEL_FILE = os.path.join(OUTPUT_FOLDER, f"ECG_PPG_{RUN_ID}.xlsx")

#Connect to ESP32 microcontroller
ser = serial.Serial(PORT, BAUD_RATE, timeout=1)

#ESP32 may reset when serial connects
time.sleep(2)

start_time = time.time()

print("Connected to ESP32")
print("Recording ECG and PPG data..")
print("Press Ctrl+C to stop")

#CSV data collection
columns = [
    "Timestamp",
    "Elapsed_Time_s",
    "ECG_RAW",
    "ECG_FILTERED",
    "THRESHOLD",
    "ECG_BPM",
    "PPG_BPM",
    "IR",
    "DIFFERENCE",
    "MISMATCH",
    "BOTH_VALID"
]

try: 
    with open(CSV_FILE, "w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=columns)
        writer.writeheader()
        while True:
            line = ser.readline().decode("utf-8", errors="ignore").strip()
            if not line:
                continue
            #Parse the tab-separated key:value fields
            data = {}
            for item in line.split("\t"):
                if ":" in item:
                    key, value = item.split(":", 1)
                    data[key.strip()] = value.strip()
            
            #ignore incomplete or unrelated lines
            if "ECG_RAW" not in data:
                continue 
            
            elapsed = time.time() - start_time 
            row = {
                "Timestamp": datetime.now().isoformat(
                    timespec="milliseconds"
                ),
                "Elapsed_Time_s": round(elapsed, 3),
                "ECG_RAW": data.get("ECG_RAW", ""),
                "ECG_FILTERED": data.get("ECG_FILTERED", ""),
                "THRESHOLD": data.get("THRESHOLD", ""),
                "ECG_BPM": data.get("ECG_BPM", ""),
                "PPG_BPM": data.get("PPG_BPM", ""),
                "IR": data.get("IR", ""),
                "DIFFERENCE": data.get("DIFFERENCE", ""),
                "MISMATCH": data.get("MISMATCH", ""),
                "BOTH_VALID": data.get("BOTH_VALID", "")
            }

            writer.writerow(row)

            #save each row immediately
            file.flush()

            print(
                f"Time: {elapsed:.2f}s | "
                f"ECG: {row['ECG_RAW']} | "
                f"ECG BPM: {row['ECG_BPM']} | "
                f"PPG BPM: {row['PPG_BPM']}"
            )

except KeyboardInterrupt:
    print("\n Recording stopped.")

finally:
    ser.close()

    #convert the recorded csv file into an Excel workbook
    df = pd.read_csv(CSV_FILE)
    df.to_excel(EXCEL_FILE, index=False)
    
    print("CSV saved:", CSV_FILE)
    print("Excel saved:", EXCEL_FILE)
    print("Total samples:", len(df))