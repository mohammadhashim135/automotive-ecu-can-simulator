# 🚘 Automotive ECU Diagnostics & CAN Bus Simulator

A Streamlit dashboard for exploring a **software-simulated vehicle network**. It creates virtual engine, transmission, and battery ECUs that exchange CAN messages, respond to diagnostic requests, and react to simulated faults.

> **No car is required.** The default setup uses an in-memory virtual CAN bus. This project is for software-in-the-loop learning and testing; it does not connect to or validate a real vehicle or physical CAN hardware.

---

## 📌 Overview

The simulator lets you interact with a small virtual vehicle network and inspect how its components behave. You can:

* View simulated engine, transmission, and battery signals
* Observe CAN traffic between the virtual ECUs
* Inject faults and inspect the resulting diagnostic trouble codes (DTCs)
* Send supported UDS diagnostic requests, including reading data and DTCs
* Reset simulated ECUs and clear stored DTCs
* Run automated checks for the simulator's software behavior

The CAN, ISO-TP, and UDS features cover the documented project scope. They are not a certification of full ISO or OEM compliance.

---

## 🚀 Features

| Feature | Description |
| --- | --- |
| 🚗 **Three Virtual ECUs** | Simulated EngineECU, transmission control unit (TCU), and battery management system (BMS) communicate over a virtual CAN bus. |
| 📊 **Live Simulator Dashboard** | Inspect ECU states, simulated signals, CAN frame counts, errors, and active DTCs. |
| 🚌 **CAN Message Monitoring** | View and log software-generated CAN frames. |
| 🧰 **UDS Diagnostic Console** | Try supported diagnostic services such as session control, simulated reset, reading data identifiers, reading DTCs, and clearing DTCs. |
| ⚠️ **Fault Injection** | Simulate conditions such as engine overheating, low battery voltage, high transmission oil temperature, and communication faults. |
| 🗂️ **DBC Signal Encoding** | Encode and decode signals using the project's DBC definitions, including scaling and byte order examples. |
| 🔐 **Frame Integrity Checks** | Exercise SAE J1850 CRC-8 checks using an embedded C99 implementation when available, with a Python fallback. |
| 🧪 **Automated Software Checks** | Run the pytest suite for simulator, protocol, fault, dashboard, and regression behavior. |

---

## 🛠️ Tech Stack

* **Python 3**
* **Streamlit** for the interactive dashboard
* **python-can** for virtual CAN messaging (and optional Linux SocketCAN)
* **cantools** for DBC signal encoding and decoding
* **ISO-TP and UDS** diagnostic protocol implementations for the documented scope
* **pytest** for automated software checks
* **Embedded C99 and ctypes** for CRC and counter-debouncing functionality, with a Python fallback

---

## 🏗️ Installation & Setup

## 1. Clone the Repository

```bash
git clone https://github.com/mohammadhashim135/automotive-ecu-can-simulator.git
cd automotive-ecu-can-simulator
```

## 2. Create and Activate a Virtual Environment

### macOS / Linux

```bash
python3 -m venv .venv
source .venv/bin/activate
```

### Windows (PowerShell)

```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
```

## 3. Install Dependencies

```bash
pip install -r requirements.txt
```

## 4. Optional: Build the C99 Core

If GCC and `make` are installed, build the optional C library:

```bash
make -C ecu/c_core
```

The project uses its Python fallback when the compiled C library is unavailable.

## 5. Run the Streamlit Dashboard

From the project root, run:

```bash
streamlit run dashboard/app.py
```

The dashboard starts with virtual ECUs and an in-memory CAN bus; it does not need a car or CAN adapter.

---

## ☁️ Deploy on Streamlit Community Cloud

1. Push this repository to GitHub.
2. Create a new app in Streamlit Community Cloud and select the repository.
3. Set **Main file path** to:

   ```text
   dashboard/app.py
   ```

4. Deploy. Streamlit installs the packages listed in `requirements.txt`.

The hosted app runs the software simulation. It cannot access a vehicle connected to your local computer.

---

## 🧪 Run the Demo and Automated Checks

Run a deterministic command-line simulation and write sample logs:

```bash
python main.py --demo
```

Run the automated pytest suite and generate reports:

```bash
python main.py --run-tests
```

Check dependencies and whether the C backend is active:

```bash
python main.py --check-env
```

---

## 📂 Project Structure

```text
automotive-ecu-can-simulator/
├── dashboard/
│   └── app.py              # Streamlit application entry point
├── simulation/             # Simulation engine and deterministic clock
├── ecu/                    # Virtual ECUs, DTC storage, and optional C core
├── can_network/            # CAN frames and virtual/SocketCAN bus management
├── diagnostics/            # ISO-TP transport and UDS client/server
├── dbc/                    # DBC file and signal codec
├── faults/                 # Fault definitions and injection
├── tests/                  # Automated software tests
├── reports/                # Test runner and generated results
├── logs/                   # Sample and generated simulation logs
├── main.py                 # CLI entry point
├── requirements.txt        # Python dependencies
└── README.md
```

---

## 📚 Documentation

* [System architecture](docs/architecture.md)
* [CAN, ISO-TP, and UDS examples](docs/protocol_examples.md)
* [Technical walkthrough and interview guide](docs/interview_guide.md)

---

## 🤝 Contributing

Contributions are welcome. Fork the repository, create a feature branch, make your changes, and open a pull request.

```bash
git checkout -b feature/my-change
git commit -m "Describe my change"
git push origin feature/my-change
```

---

---

## 👨‍💻 Author

Developed by [Mohammad Hashim](https://github.com/mohammadhashim135).
