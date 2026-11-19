.. _drp_ai_deployment:

Validate and Profile Compiled Models
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

After you compile a model with DRP-AI TVM, check how the model behaves on the RZ/V2H RDK board before you integrate it into an application.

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
     - YOLOX hand detection
   * - ``yolov8_detect``
     - ``detection``
     - YOLOv8 rock-paper-scissors gesture detection
   * - ``yolov8_obb``
     - ``obb_detection``
     - YOLOv8 oriented bounding box (OBB) detection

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
     - ``mera``, ``mera2_runtime``, and ``tvm`` wheels from `DRP-AI TVM v2.8.0-hotfix2 <https://github.com/renesas-rz/rzv_drp-ai_tvm/tree/v2.8.0-hotfix2/how-to/python>`__; ``python3-opencv`` 4.6.0, preinstalled on the RZ/V2H RDK Ubuntu image
   * - Tools
     - ``ssh``, ``rsync``, and ``sshpass`` for password login
     - SSH server, ``rsync``, ``python3-venv``

Set Up the RZ/V2H RDK
"""""""""""""""""""""

On Ubuntu 24.04, the system Python does not accept ``pip`` installations (PEP 668), so the MERA and TVM wheels go into a virtual environment. The virtual environment also uses the OpenCV 4.6.0 package that is preinstalled on the RZ/V2H RDK Ubuntu image. The board needs internet access while ``pip`` installs the wheel dependencies.

Run the following steps on the board:

1. Install the Python ``venv`` module and ``rsync``:

   .. code-block:: bash

      sudo apt update
      sudo apt install -y python3-venv rsync

2. Create the workspace and the virtual environment. Check that Python is 3.12 and OpenCV is 4.6.0:

   .. code-block:: bash

      mkdir -p ~/drpai_ws
      cd ~/drpai_ws
      python3 --version
      python3 -c "import cv2; print(cv2.__version__)"
      python3 -m venv --system-site-packages .venv
      source .venv/bin/activate

   The ``--system-site-packages`` option gives the virtual environment access to the preinstalled OpenCV package.

3. Download the MERA and TVM wheels:

   .. code-block:: bash

      TVM_REF=v2.8.0-hotfix2
      BASE=https://raw.githubusercontent.com/renesas-rz/rzv_drp-ai_tvm/${TVM_REF}/how-to/python
      for whl in \
          mera-2.6.0-cp312-cp312-linux_aarch64.whl \
          mera2_runtime-2.6.0-cp312-cp312-linux_aarch64.whl \
          tvm-0.7.0.dev1619+g57142b014-cp312-cp312-linux_aarch64.whl; do
        curl -fL -o "$whl" "$BASE/$whl"
      done

4. Install the wheels into the virtual environment:

   .. code-block:: bash

      pip install ./*.whl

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

The repository includes a compiled MediaPipe hand landmark model in ``examples/mediapipe_hand_landmark/``. The ``settings.json`` file in the repository runs it against the ``mediapipe_hand_keypoints`` dataset. Run it to check the setup before you evaluate your own models:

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
   * - Detection, OBB detection
     - Precision, recall, F1 score, mean intersection over union (IoU), mean average precision (mAP) at an IoU of 0.50, and mAP averaged over IoU values from 0.50 to 0.95
   * - 2D keypoints
     - Mean end-point error (EPE) in pixels, normalized mean error (NME), and percentage of correct keypoints (PCK)

For the example model, ``reports/mediapipe/evaluation/evaluation_summary.md`` shows a mean EPE of about 3.80 px and a PCK of about 0.91.

``profiling_report.md`` contains the following values:

- Latency of the preprocess, the inference, and the postprocess of each image, as minimum, mean, median, 95th percentile, and maximum. Pipeline FPS is 1000 divided by the mean total latency in milliseconds. The latency excludes image decoding and model load.
- CPU usage of the inference process and of the board, on a scale of 0% to 100% of all CPU cores.
- Memory usage in GB: the baseline, the value after model load, the peak, and the growth.

Before the measurement, the board runs the complete pipeline twice on the first image without timing, so the first measured image does not include one-time initialization. ``profiling_visualization.html`` is a self-contained file; open it in a web browser.

For the meaning of each value, see `Understanding the Numbers <https://github.com/renesas-rdk/drp-ai-deployment/blob/main/docs/USER_GUIDE.md#understanding-the-numbers>`__ in the User Guide.

Evaluate Your Own Model
"""""""""""""""""""""""

To evaluate a model that you compiled, for example with the :ref:`DRP-AI Model Compilation Tutorials <tutorial_prerequisites>`, add a run to ``settings.json``. The following procedure uses the YOLOX hand detection model, which the tutorial writes to ``$TVM_ROOT/data/yolox_hand_fhd_crop``:

1. Copy the compiled model folder to the host PC, for example to ``~/models/yolox_hand_fhd_crop``.

2. Add the following entry to the ``runs`` list in ``settings.json``:

   .. code-block:: json

      {
        "name": "yolox_eval",
        "model": "yolox",
        "model_key": "yolox_hand",
        "model_path": "/home/<user>/models/yolox_hand_fhd_crop",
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
      * - ``yolov8_detect``
        - ``yolov8_rps``
        - ``datasets_ground_truth/yolov8_rps``
      * - ``yolov8_obb``
        - ``yolov8n_obb_soft_objects``
        - ``datasets_ground_truth/yolov8_obb_soft_objects``
      * - ``hrnetv2``
        - None
        - ``datasets_ground_truth/hrnetv2_hand_keypoints``
      * - ``mediapipe``
        - None
        - ``datasets_ground_truth/mediapipe_hand_keypoints``

3. Run the new entry:

   .. code-block:: bash

      python3 drpai.py --run yolox_eval

4. Check ``reports/yolox_eval/evaluation/evaluation_summary.md``. On the bundled dataset, the YOLOX model gives a precision, a recall, and an mAP at 0.50 of 0.80.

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
   * - ``ModuleNotFoundError: No module named 'mera'`` in ``board_stderr.log``
     - Set ``board.venv`` to the absolute path of the virtual environment on the board.
   * - Exit code ``1``: ``dataset target model ... does not match run model ...``
     - Select the dataset that matches ``model``, or correct ``target_model.model_name`` in ``dataset_meta.json``.
   * - Exit code ``3``: the board job fails during model load
     - Check ``board_stderr.log``. Check that the model folder is complete and that it matches the MERA runtime on the board.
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

The compiled MediaPipe Hand Landmark example model in ``examples/mediapipe_hand_landmark/`` is distributed under the Apache License 2.0.

For more information, see `Model Licenses <https://github.com/renesas-rdk/drp-ai-deployment/blob/main/drpai/models/LICENSE.md>`__ in the DRP-AI Deployment repository.
