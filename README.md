# Airbrakes CFD automation (Flight, WT)
This repository contains Python scripts to automagically orchestrate Ansys into running 38 Airbrakes cases for flight configuration or wind tunnel configuration.

## How to
Drop the contents of this repo into `C:\airbrakes_CFD`; this is the easiest way to go about this.

### Wind tunnel
#### 1 -- CAD Export
Open the wind tunnel CFD assembly (`K:\SARP UW\IREC 26-27\Payload\Airbrakes\Testing\Wind Tunnel\26-27 Wind Tunnel CFD Model`) and run the `01_cad_export/export_all_configs.swp` macro in Solidworks (Tools > Macros). This'll output `.x_t` files under `C:\airbrakes_CFD\CAD_exports`. It's the easiest to just keep the files here.
#### 2 -- CAD Prep
Open Discovery, click File > Script Editor and then load in `02_cad_prep/batch_prep_pmdb_wt.py`, and then run it. It'll take a few minutes but then a folder with `.pmdb` files containing simulation domains will appear under `C:\airbrakes_CFD\PMDB_exports_WT`.
#### 3 -- CFD Sweep
You need Python for this next bit, which can be installed from sources online or by running `python` in Powershell and installing through the prompt. First, make sure that the Python script points to a valid installation of Ansys (`FLUENT_EXE` on line 14 of `03_cfd_sweep/run_cfd_sweep_wt.py`). You may need a Research license or whatever cause the resulting meshes are usually on the order of 3-4 million cells.

The easiest way to fulfill the dependencies for the python script is to create a virtual environment. These are the commands that work in Powershell.

```
PS C:\> cd C:\airbrakes_CFD\03_cfd_sweep

PS C:\airbrakes_CFD\03_cfd_sweep> python3 -m venv venv

PS C:\airbrakes_CFD\03_cfd_sweep> .\venv\Scripts\Activate.ps1

(venv) PS C:\airbrakes_CFD\03_cfd_sweep> pip install -r requirements.txt

...

(venv) PS C:\airbrakes_CFD\03_cfd_sweep> python3 .\run_cfd_sweep_wt.py
```

There are options available, use `--help` to see a summary.

