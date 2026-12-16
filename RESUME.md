# Project Resume Guide (Hinglish) 🤖

Agar aap kaafi time baad project resume kar rahe hain ya modifications ke baad setup karna chahte hain, toh ye steps follow karein:

### 1. Simulation Setup (Sabse Pehle)
Sabse pehle CoppeliaSim open karein aur ensure karein ki simulation **STOPPED** state mein hai.
- Terminal mein ye command chalayein:
  `python sim_setup/build_scene.py`
- Isse robot ka mass (stability fix), new books, aur Cupboard 2 ka setup sim mein update ho jayega.
- Phir CoppeliaSim mein **File > Save Scene As...** karke scene save kar lein.

### 2. Simulation Start
Ab CoppeliaSim mein **Simulation START** (Play button) dabayein.

### 3. System Run (The Easy Way)
Sab kuch ek saath start karne ke liye root folder mein maujood batch file chalayein:
- `run.bat`
- Isse Backend, Browser (GUI), aur Robot Worker teeno parallel mein start ho jayenge.

### 4. Manual Run (Agar run.bat nahi use karna)
Agar manually chalana hai toh 3 alag terminals chahiye:
- **Terminal 1 (Backend):** `python -m uvicorn app:app --port 8000`
- **Terminal 2 (Robot Worker):** `python main_system.py --mode worker`
- **Terminal 3 (GUI):** `python gui_dashboard.py`

### 5. Testing the New Workflow
- **Issue Book:** GUI se kisi book ko "Issue" karein. Robot Cupboard 1 se book utha kar table pe rakhega.
- **Return Book:** GUI se "Return" request karein. Robot table se book utha kar use **Cupboard 2** mein place karega.

**Note:** Agar robot ki movement ajeeb lage toh `python main_system.py --calibrate --no-auth` chala kar wheels calibrate kar lein.
