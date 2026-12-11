.. _drp_ai_deployment:

Validate and Profile Compiled Models
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

After you compile a model with RUHMI MPU DRP-AI3 v3.0.0, check how the model behaves on the RZ/V2H RDK board before you integrate it into an application.

The DRP-AI Deployment tool evaluates and profiles models compiled for the DRP-AI accelerator. For a compiled model, it answers two questions:

- Does the model produce correct results?
- Is the model fast and light enough for the target?

One command on the host PC runs the complete flow. The tool copies the code, the compiled model, and the images to the board, runs the inference on the board, copies the results back, and computes the accuracy and the profiling reports on the host PC. The following figure shows the flow.

.. figure:: ../../../images/drp_ai_deployment_flow.png
   :alt: Deployment flow over the host PC and the RZ/V2H RDK
   :width: 100%
   :align: center

   Deployment flow over the host PC and the RZ/V2H RDK

The source code and the documentation of the tool are in the `DRP-AI Deployment <https://github.com/renesas-rdk/drp-ai-deployment>`__ repository.

.. note::

   The tool does not compile models. Compile the model first, as described in :ref:`DRP-AI Model Compilation Tutorials <tutorial_prerequisites>` and :ref:`How to Deploy Model Files <how_to_deploy_model_files>`.

Supported Models
""""""""""""""""

The tool supports the following model types. They correspond to the models of the :ref:`DRP-AI Model Compilation Tutorials <tutorial_prerequisites>`.

.. list-table::
   :header-rows: 1
   :widths: 20 20 60

   * - Model name
     - Task
     - Description
   * - ``mediapipe``
     - ``keypoint_2d``
     - MediaPipe hand landmark
   * - ``hrnetv2``
     - ``keypoint_2d``
     - HRNetV2 hand keypoints
   * - ``yolox``
     - ``detection``
     - YOLOX detection, with the output cut at the three head concatenations
   * - ``yolov8_detect``
     - ``detection``
     - YOLOv8 detection

The tool supports only model folders compiled with RUHMI MPU DRP-AI3 v3.0.0 (DRP-AI Translator i8). It rejects a RUHMI 2.x (MERA) model folder before it contacts the board.

To add a model type that the tool does not support, see `Adding a Model <https://github.com/renesas-rdk/drp-ai-deployment/blob/main/docs/ADDING_A_MODEL.md>`__ in the DRP-AI Deployment repository.

Requirements
""""""""""""

The host PC and the board need the following software:

.. list-table::
   :header-rows: 1
   :widths: 16 42 42

   * - Item
     - Host PC
     - RZ/V2H RDK
   * - OS
     - Ubuntu 24.04 LTS
     - Ubuntu 24.04
   * - Python
     - 3.12
     - 3.12 (system Python)
   * - Python packages
     - PyYAML (``python3-yaml``). Optional: ``pandas``, for tables in the terminal.
     - NumPy, PyYAML, and ``python3-opencv`` 4.6.0, preinstalled on the RZ/V2H RDK Ubuntu image
   * - Tools
     - ``ssh``, ``rsync``, and ``sshpass`` for password login
     - SSH server, ``rsync``, ``python3-venv``, ``g++``
   * - DRP-AI
     - None
     - DRP-AI driver with ``/dev/drpai0`` and ``/usr/include/linux/drpai.h``, included in the RZ/V2H RDK Ubuntu image

Set Up the RZ/V2H RDK
"""""""""""""""""""""

The tool builds a small native library on the board the first time it runs, so the board needs a C++ compiler and the DRP-AI driver header ``linux/drpai.h``. The RZ/V2H RDK Ubuntu image includes the header. The tool needs no extra Python package on the board: NumPy, PyYAML, and OpenCV 4.6.0 come with the image, and a virtual environment reuses them.

Run the following steps on the board:

1. Install the Python ``venv`` module, ``rsync``, and the C++ compiler:

   .. code-block:: bash

      sudo apt update
      sudo apt install -y python3-venv rsync g++

2. Check that the DRP-AI device and its header exist:

   .. code-block:: bash

      ls -l /dev/drpai0 /usr/include/linux/drpai.h

3. Create the workspace and the virtual environment. Check that Python is 3.12 and OpenCV is 4.6.0:

   .. code-block:: bash

      mkdir -p ~/drpai_ws
      cd ~/drpai_ws
      python3 --version
      python3 -c "import cv2; print(cv2.__version__)"
      python3 -m venv --system-site-packages .venv

   The ``--system-site-packages`` option gives the virtual environment access to the preinstalled NumPy, PyYAML, and OpenCV packages.

The tool creates the rest of the workspace (the repository mirror, the model folders, and the job directories) when it runs.

With the default setup, the workspace is ``/home/ubuntu/drpai_ws`` and the virtual environment is ``/home/ubuntu/drpai_ws/.venv``. The ``settings.json`` file in the repository uses these paths. If you use another user or another path, change ``board.workspace`` and ``board.venv`` in ``settings.json``.

Set Up the Host PC
""""""""""""""""""

Run the following steps on the host PC:

1. Install the tools:

   .. code-block:: bash

      sudo apt install -y rsync sshpass python3-yaml

2. Clone the repository:

   .. code-block:: bash

      git clone https://github.com/renesas-rdk/drp-ai-deployment.git
      cd drp-ai-deployment

3. Check that you can log in to the board:

   .. code-block:: bash

      ssh ubuntu@<board_ip>

4. Set up the login for the tool. The tool runs ``ssh`` and ``rsync`` several times for each run, so it cannot ask you for a password. Use one of the following methods:

   - Password login: the ``settings.json`` file in the repository reads the board password from the ``BOARD_PASSWORD`` environment variable. Export the variable in the terminal that runs the tool:

     .. code-block:: bash

        export BOARD_PASSWORD=ubuntu

   - Key-based login: copy your public key to the board, and remove the ``password_env`` line from ``settings.json``:

     .. code-block:: bash

        ssh-copy-id ubuntu@<board_ip>

   .. note::

      ``password_env`` holds the name of the environment variable, not the password. The default password of the ``ubuntu`` user on the RZ/V2H RDK is ``ubuntu``; if you changed it, export your password instead.

Quick Start
"""""""""""

The repository includes a MediaPipe hand landmark model compiled with RUHMI MPU DRP-AI3 v3.0.0 in ``examples/mediapipe_hand_landmark/``. The ``settings.json`` file in the repository runs it against the ``mediapipe_hand_keypoints`` dataset. Run it to check the setup before you evaluate your own models:

1. Open ``settings.json`` and set ``board.host`` to the IP address of your board.

2. Run the tool from the repository root:

   .. code-block:: bash

      python3 drpai.py

   The tool runs detection mode on one image and evaluation mode on the dataset, and prints the path of each report.

3. Check the reports in ``reports/mediapipe/``, as described in `Check the Results`_.

Check the Results
"""""""""""""""""

The tool writes the reports to the ``reports/`` directory on the host PC:

.. code-block:: text

   reports/
     summary.md                          summary of the runs of the last invocation
     <run_name>/
       detection/                        detection mode
         embedded_prediction_set.json    predictions, latency, and profiling data
         board_stderr.log                board-side error output
         visualizations/                 prediction overlays
       evaluation/                       evaluation mode
         evaluation_summary.md           accuracy metrics
         evaluation_per_sample.csv       metrics per image
         profiling_report.md             latency, CPU usage, and memory usage
         profiling_visualization.html    profiling charts
         board_stderr.log
         visualizations/

Each invocation of ``drpai.py`` replaces ``summary.md`` with the runs of that invocation only. To compare several runs in one table, run them in one invocation.

``evaluation_summary.md`` contains the following metrics:

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Task
     - Metrics
   * - Detection, oriented bounding box (OBB) detection
     - Precision, recall, F1 score, mean intersection over union (IoU), mean average precision (mAP) at an IoU of 0.50, and mAP averaged over IoU values from 0.50 to 0.95
   * - 2D keypoints
     - Mean end-point error (EPE) in pixels, normalized mean error (NME), and percentage of correct keypoints (PCK)

.. note::

   OBB detection is not available. It is not verified on hardware with RUHMI 3.0. You can use it with your own model, but correct results are not guaranteed.

For the example model, ``reports/mediapipe/evaluation/evaluation_summary.md`` shows a mean EPE of about 4.08 px and a PCK of about 0.95.

``profiling_report.md`` contains the following values:

- Latency of the preprocess, the inference, and the postprocess of each image, as minimum, mean, median, 95th percentile, and maximum. Pipeline FPS is 1000 divided by the mean total latency in milliseconds. The latency excludes image decoding and model load.
- CPU usage of the inference process and of the board, on a scale of 0% to 100% of all CPU cores.
- Memory usage in GB: the baseline, the value after model load, the peak, and the growth.

Before the measurement, the board runs the complete pipeline twice on the first image without timing, so the first measured image does not include one-time initialization. ``profiling_visualization.html`` is a self-contained file; open it in a web browser.

For the meaning of each value, see `Understanding the Numbers <https://github.com/renesas-rdk/drp-ai-deployment/blob/main/docs/USER_GUIDE.md#understanding-the-numbers>`__ in the User Guide.

Evaluate Your Own Model
"""""""""""""""""""""""

To evaluate a model that you compiled with RUHMI MPU DRP-AI3 v3.0.0, add a run to ``settings.json``. The following procedure uses the RUHMI 3.0 build of the YOLOX hand detection model in ``config/models/yolox_hand/`` of `rzv_pose_estimation <https://github.com/renesas-rdk/rzv_pose_estimation>`__:

1. Copy the compiled model folder to the host PC, for example to ``~/models/yolox_hand``.

2. Add the following entry to the ``runs`` list in ``settings.json``:

   .. code-block:: json

      {
        "name": "yolox_eval",
        "model": "yolox",
        "model_key": "yolox_hand",
        "model_path": "/home/<user>/models/yolox_hand",
        "evaluation": { "dataset": "datasets_ground_truth/yolox_hand_bbox" }
      }

   ``model`` selects the model type, and ``model_key`` selects the label map and the tuning values in ``models_config.yaml``. The following table lists the values for each model type:

   .. list-table::
      :header-rows: 1
      :widths: 25 35 40

      * - ``model``
        - ``model_key``
        - Bundled dataset
      * - ``yolox``
        - ``yolox_hand``
        - ``datasets_ground_truth/yolox_hand_bbox``
      * - ``yolox``
        - ``yolox_soft_objects``
        - ``datasets_ground_truth/yolox_soft_objects``
      * - ``hrnetv2``
        - None
        - ``datasets_ground_truth/hrnetv2_hand_keypoints``
      * - ``mediapipe``
        - None
        - ``datasets_ground_truth/mediapipe_hand_keypoints``

3. Run the new entry:

   .. code-block:: bash

      python3 drpai.py --run yolox_eval

4. Check ``reports/yolox_eval/evaluation/evaluation_summary.md``. On the bundled dataset, the RUHMI 3.0 build of the YOLOX model gives a precision, a recall, and an mAP at 0.50 of 0.40.

To evaluate the model on your own images, create a ground-truth dataset with ``scripts/prepare_ground_truth_dataset.py``, and set ``evaluation.dataset`` to it. See `Ground-Truth Datasets <https://github.com/renesas-rdk/drp-ai-deployment/blob/main/docs/USER_GUIDE.md#ground-truth-datasets>`__ in the User Guide. For all settings and command-line options, see the `User Guide <https://github.com/renesas-rdk/drp-ai-deployment/blob/main/docs/USER_GUIDE.md>`__.

If the model type is not in `Supported Models`_, see `Adding a Model <https://github.com/renesas-rdk/drp-ai-deployment/blob/main/docs/ADDING_A_MODEL.md>`__.

Troubleshooting
"""""""""""""""

The following table lists common problems:

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Symptom
     - Solution
   * - Exit code ``2``: ``environment variable 'BOARD_PASSWORD' (board.password_env) is not set``
     - Run ``export BOARD_PASSWORD=ubuntu`` (or your board password) in the terminal that runs the tool.
   * - Python traceback that ends with ``FileNotFoundError: [Errno 2] No such file or directory: 'sshpass'``
     - Install ``sshpass`` with ``sudo apt install -y sshpass``, or use key-based login.
   * - Exit code ``2``: ``workspace does not exist``
     - Create the workspace and the virtual environment on the board, as described in `Set Up the RZ/V2H RDK`_.
   * - Exit code ``2``: connection refused or permission denied
     - Check ``host``, ``user``, and the credentials. Check that ``ssh <user>@<host>`` works in a terminal.
   * - Exit code ``1``: ``... is a RUHMI 2.x (MERA) model folder``
     - Compile the model with RUHMI MPU DRP-AI3 v3.0.0.
   * - Exit code ``3``: ``native runtime build failed``
     - Read the compiler output in the message. Install ``g++`` on the board, and check that ``/usr/include/linux/drpai.h`` exists.
   * - Exit code ``3``: ``DRP-AI device /dev/drpai0 not found``
     - Check the board image and the DRP-AI driver with ``ls -l /dev/drpai0``.
   * - Exit code ``1``: ``dataset target model ... does not match run model ...``
     - Select the dataset that matches ``model``, or correct ``target_model.model_name`` in ``dataset_meta.json``.
   * - Exit code ``3``: the board job fails during model load
     - Check the ``DrpAiRuntimeWrapper`` messages in ``board_stderr.log``. Check that the model folder is the complete output of the DRP-AI Translator i8.
   * - Exit code ``1``: ``model_path not found``
     - Correct ``model_path`` of the run. A relative path resolves from the directory of ``settings.json``.

To see every remote command and the complete ``rsync`` output, add ``--verbose``. For the complete list of problems, see `Troubleshooting <https://github.com/renesas-rdk/drp-ai-deployment/blob/main/docs/USER_GUIDE.md#troubleshooting>`__ in the User Guide.

Next Steps
""""""""""

The DRP-AI Deployment repository has the following documents:

- `User Guide <https://github.com/renesas-rdk/drp-ai-deployment/blob/main/docs/USER_GUIDE.md>`__: the settings file, the command line, the reports, the metrics, the datasets, and troubleshooting.
- `Adding a Model <https://github.com/renesas-rdk/drp-ai-deployment/blob/main/docs/ADDING_A_MODEL.md>`__: how to add a model type that the tool does not support.

License
"""""""

The DRP-AI Deployment tool is licensed under the GNU Affero General Public License v3.0.

The post-processing code in ``drpai/models/`` targets third-party models that have their own licenses. The following table describes each model and shows the license of the original model. Check the license of the original model before you use or redistribute the model.

.. list-table::
   :header-rows: 1
   :widths: 30 50 20

   * - File
     - Description
     - License
   * - ``drpai/models/hrnetv2.py``
     - `HRNetV2 (MMPose) <https://github.com/open-mmlab/mmpose>`__ heatmap-based 2D keypoint estimation
     - Apache License 2.0
   * - ``drpai/models/mediapipe.py``
     - `MediaPipe Hand Landmark <https://github.com/google-ai-edge/mediapipe>`__ 21-point hand landmark estimation on a cropped hand image
     - Apache License 2.0
   * - ``drpai/models/yolox.py``
     - `YOLOX <https://github.com/Megvii-BaseDetection/YOLOX>`__ object detection with axis-aligned bounding boxes
     - Apache License 2.0
   * - ``drpai/models/yolov8_detect.py``
     - `YOLOv8 <https://github.com/ultralytics/ultralytics>`__ object detection with axis-aligned bounding boxes
     - AGPL-3.0
   * - ``drpai/models/yolov8_obb.py``
     - `YOLOv8 OBB <https://github.com/ultralytics/ultralytics>`__ object detection with oriented bounding boxes
     - AGPL-3.0

The compiled MediaPipe Hand Landmark example model in ``examples/mediapipe_hand_landmark/`` is distributed under the Apache License 2.0. ``drpai/native/DrpAiRuntimeWrapper.h`` and ``drpai/native/DrpAiRuntimeWrapper.cpp`` are unchanged copies from RUHMI MPU DRP-AI3 v3.0.0, distributed under the Apache License 2.0.

For more information, see `Model Licenses <https://github.com/renesas-rdk/drp-ai-deployment/blob/main/drpai/models/LICENSE.md>`__ in the DRP-AI Deployment repository.
