# Aisle Assist: Semi-Autonomous Smart Shopping Cart (Automatic Price Calculation)

The price calculation subsystem weighs and recognises grocery items as they are placed in (or taken out of) the cart, keeps a running list of what is inside, and computes the cost of each item and the total. The result is published to the web app ([thesis_app](https://github.com/jsdgbernardo/thesis_app)) as a live receipt.

It combines two independent sensors:

- **Load cell (HX711) under the cart basket**: detects *that* something was added or removed and measures *how much* its weight changed.
- **Camera + YOLO object detector**: detects *what* is in the basket.

Using both makes the result more reliable than either alone. When they agree the confidence is HIGH; when only one identifies the item, the cart still uses it (MEDIUM); when they disagree, a set of rules decides which one to trust.

Part of the [Semi-Autonomous Shopping Cart](README.md).
## How it works

```
 HX711 load cell ──► WeightSensor.read_weight()
                        │  weight changed and stabilised
                        ▼
                  CartNode (calculation.py) ── camera/capture (Bool) ──► webcam.py
                        ▲                                                   │ camera/image
                        │                                                   ▼
        camera/detected (annotated image)  ◄── yolo_model.py (ONNX, 640x640)
        camera/detections (JSON)           ◄──────────┘
                        │
                        ▼
   resolve():  detect by weight  +  detect by YOLO  →  compare  →  add / remove from cart
                        │
                        ▼
        Receipt.write_cart_file()  →  cart.json  and  app/receipt (JSON String)  →  rosbridge  →  web app
```

1. **Weight change** (`weight.py`): readings are averaged and compared with the previous reading. A change larger than 5 g starts a "change detected" state; once 5 consecutive readings agree within 5 g the weight is considered stable. The result is `{action: "added" | "removed", weight: grams}`. The node ignores changes below 4 g.
2. **Capture trigger** (`calculation.py`): `CartNode` publishes `True` on `camera/capture`.
3. **Camera** (`webcam.py`): the node keeps reading the webcam in a background thread so frames are fresh, and publishes the latest frame on `camera/image` when triggered.
4. **YOLO inference** (`yolo_model.py`): runs the ONNX model, filters detections below 0.25 confidence, counts items per class, compares the counts with the previous frame to work out which classes were *added* or *removed*, and publishes the annotated image (`camera/detected`) and a JSON message (`camera/detections`) with class names, confidences, boxes, the added/removed items and a `selected_item`.
5. **Resolve** (`calculation.py`): once both the annotated image and detections for the same trigger have arrived, the node:
   - looks up the item by **weight** (`expected_weight ± weight_tolerance` in `grocery_items.json`; the closest match wins, and confidence = 1 - diff/tolerance),
   - looks up the item by **YOLO** (the pre-selected added/removed item, or the class whose count changed, or the top detection),
   - **compares** the two (below) and updates the cart,
   - rewrites `cart.json` and publishes the receipt.

### Decision rules

| Weight match | YOLO match | Result | Confidence |
| :--- | :--- | :--- | :--- |
| Item A | Same class as A | A | `HIGH` (source: both) |
| Packaged item | Produce item | YOLO's item | `CONFLICT` (YOLO wins) |
| Item A | Different item of the same type (both packaged or both produce) | Whichever has the higher confidence (weight confidence vs YOLO confidence; ties go to weight) | `CONFLICT` |
| Item A | none | A | `MEDIUM` (source: weight) |
| none | Item B | B | `MEDIUM` (source: YOLO) |
| none | none | Cart is rebuilt from what YOLO currently sees | none |

For products that come in more than one size (e.g. milk, Piattos, Pringles) the variant whose `expected_weight` is closest to the measured weight is chosen.

### Pricing

| Item type | Price field meaning | Subtotal |
| :--- | :--- | :--- |
| `packaged` | Price per piece | `price × count` |
| `produce` | Price per kilogram | `price × (total weight in g / 1000)` |

The total is the sum of all subtotals. The receipt message published on `app/receipt` looks like:

```json
{
  "items": [{"item_name": "Sugar", "price": 16.4, "count": 1, "subtotal": 16.4}],
  "total": 16.4,
  "last_updated": "2026-04-11T14:50:54"
}
```

## Files in this subsystem

| Path | Role |
| :--- | :--- |
| `src/price/price/calculation.py` | `CartNode` (executable `calculation`): sensor fusion, cart state, entry point of the subsystem |
| `src/price/price/weight/weight.py` | `WeightSensor`: HX711 reading, taring, calibration, change/stability detection |
| `src/price/price/helpers/app_receipt.py` | `Receipt`: computes subtotals/total, writes `cart.json`, publishes `app/receipt` |
| `src/price/items/grocery_items.json` | Item database: name, type, expected weight, tolerance, price, YOLO class ID, shelf coordinates |
| `src/price/items/class_names.json` | Class ID → class name map of the YOLO model (22 classes) |
| `src/price/launch/launch_price.launch.py` | Starts `calculation`, `webcam` and `yolo` together |
| `src/camera/camera/webcam.py` | `Webcam` node (executable `webcam`): camera capture on trigger |
| `src/model/model/yolo_model.py` | `YoloModel` node (executable `yolo`): ONNX inference |
| `src/model/onnx/s_epoch60.onnx` | Deployed YOLO11s model (`my_model.onnx` is an alternative) |
| `src/price/package.xml`, `setup.py` (and the same in `camera/`, `model/`) | ROS 2 package definitions and entry points |

`grocery_items.json` is shared with the path planning subsystem, which reads the `x_coordinate` and `y_coordinate` of each item.

The model's training data and training steps are documented in `Model/Datasets/README.md` (outside this repository, in the thesis folder).

### Topics

| Topic | Type | Publisher → Subscriber |
| :--- | :--- | :--- |
| `camera/capture` | `std_msgs/Bool` | `calculation` → `webcam` |
| `camera/image` | `sensor_msgs/Image` | `webcam` → `yolo` |
| `camera/detected` | `sensor_msgs/Image` | `yolo` → `calculation` (annotated frame, also saved to `/tmp/annotated.jpg`) |
| `camera/detections` | `std_msgs/String` (JSON) | `yolo` → `calculation` |
| `camera/diff` | `std_msgs/String` (JSON) | `yolo` → (added / removed classes since the last frame) |
| `app/receipt` | `std_msgs/String` (JSON) | `calculation` → web app via rosbridge |

## Hardware setup (load cell)

The load sensor code runs on the Raspberry Pi that has the load cell; it is not a separate ROS package but is part of `calculation.py`.

1. Mount the load cell so the basket platform is **suspended** on it.
2. Solder/connect the load cell wires to the **HX711** board.
3. Connect the HX711 to the Raspberry Pi 4: **DT → GPIO 5** and **SCK → GPIO 6** (these differ from the pins in most online tutorials; they match `HX711(5, 6)` in `weight.py`), plus power and ground.
4. Install the GPIO libraries on the Pi:

   ```bash
   sudo apt install -y python3-rpi.gpio
   python3 -m venv --system-site-packages venv
   source venv/bin/activate
   pip install RPi.GPIO git+https://github.com/tatobari/hx711py
   ```

   The GPIO pins need root access, so scripts are run with `sudo venv/bin/python filename.py`. If you launch the ROS node, make sure the process can access GPIO and that `hx711` is importable in the environment used for `ros2`.

### Calibration

Reference: <https://hughevans.dev/load-cell-raspberry-pi/>

1. Run the calibration script with a known weight and note the calibration value: `sudo venv/bin/python weight_calibration_test.py`
2. Check readings with: `sudo venv/bin/python weight_scale.py`
3. Put the value in `weight.py` (`self.calibration_value`, currently `-115.9`). The scale is tared at start-up, so **start the node with the basket empty**.

These calibration scripts are separate from the ROS workspace and are not included in this repository.

## How to run

Prerequisites: Ubuntu 22.04, ROS 2 Humble, and the Python packages `onnxruntime`, `opencv-python`, `numpy`, `pyyaml`, `cv_bridge`, `RPi.GPIO` and `hx711`. A USB webcam and the HX711 must be connected to the Raspberry Pi.

```bash
cd ~/thesis_cart
git pull --rebase origin main

# build the three packages of this subsystem
colcon build --packages-select price camera model --cmake-clean-cache
source install/setup.bash

# start the weight/price node, the camera and the YOLO model
ros2 launch price launch_price.launch.py
```

Then place an item in the basket. The terminal logs `Weight change detected`, `Capture requested`, the YOLO detections, the weight vs YOLO comparison and `Receipt updated`.

To see the output:

```bash
ros2 topic echo /app/receipt
```

or open the web app (see [thesis_app](https://github.com/jsdgbernardo/thesis_app)), which needs rosbridge running (`ros2 launch rosbridge_server rosbridge_websocket_launch.xml`).

To run the nodes individually:

```bash
ros2 run camera webcam
ros2 run model yolo
ros2 run price calculation
```

## Adding or changing an item

1. Add the item to `src/price/items/grocery_items.json`:

   ```json
   "sugar": {
     "item_name": "Sugar",
     "item_type": "packaged",
     "expected_weight": 250.8,
     "weight_tolerance": 5,
     "price": 16.4,
     "yolo_class_id": "Sugar",
     "x_coordinate": 0.0,
     "y_coordinate": 0.0
   }
   ```

   - `item_type`: `packaged` (price per piece) or `produce` (price per kg; `expected_weight` is `0.0` because the weight varies).
   - `yolo_class_id` must match the model's class name (with `-` for spaces, e.g. `Datu-Puti-Soy-Sauce`).
   - Items sold in several sizes are written as a **list** of entries under one key, each with its own `expected_weight` and `price`.
   - `x_coordinate` / `y_coordinate` are the item's location in the map frame, used by path planning.
2. If it is a new product, the YOLO model must be retrained and `class_names.json` updated (see `Model/Datasets/README.md`).
3. Rebuild the package: `colcon build --packages-select price` and source `install/setup.bash`. The JSON is installed to the package `share` directory, so a rebuild (or `--symlink-install`) is needed for changes to take effect.

## Authors

| Author | Contact |
| :--- | :--- |
| Lorraine Pearl B. Malubag | lorraine.malubag@student.ateneo.edu |
