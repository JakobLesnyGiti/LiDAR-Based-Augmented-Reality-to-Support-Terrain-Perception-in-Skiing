# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

import csv
import os
import re
import time

import psutil


# --------------------------------------------------
# PERFORMANCE LOGGER
# --------------------------------------------------

class PerformanceLogger:

    BENCHMARK_SCAN_COUNTS = [
        #3,
        #5,
        #10,
        #15,
        #20,
        #25,
        26,
    ]

    WARMUP_DURATION_S = 10.0
    MEASUREMENT_DURATION_S = 300.0
    COOLDOWN_DURATION_S = 10.0

    LOG_INTERVAL_S = 1.0

    # --------------------------------------------------

    def __init__(
        self,
        base_log_directory="performance_logs"
    ):

        self.base_log_directory = base_log_directory

        # --------------------------------------------------
        # FIND CORRECT BENCHMARK RUN DIRECTORY
        # --------------------------------------------------

        self.log_directory = self._select_log_directory()

        print(
            f"Performance benchmark directory: "
            f"{self.log_directory}"
        )

        # --------------------------------------------------
        # FIND FIRST MISSING / INCOMPLETE TEST
        # --------------------------------------------------

        self.current_test_index = (
            self._find_first_incomplete_test()
        )

        # Because _select_log_directory() creates a new
        # directory if the latest run was already complete,
        # normally an incomplete test must exist here.
        if self.current_test_index is None:
            self.current_test_index = 0

        # --------------------------------------------------
        # BENCHMARK STATE
        # --------------------------------------------------

        self.phase = "waiting"

        self.phase_start_time = None
        self.interval_start_time = None

        self.current_file = None
        self.current_writer = None

        self._reset_interval_values()

        # Prime CPU measurement
        psutil.cpu_percent(
            interval=None
        )

        print("")
        print("======================================")
        print("PERFORMANCE BENCHMARK INITIALIZED")
        print(
            f"Run directory: "
            f"{self.log_directory}"
        )
        print(
            f"Starting / resuming with: "
            f"{self.get_current_scan_count()} merged scans"
        )
        print("======================================")

    # ==================================================
    # DIRECTORY HANDLING
    # ==================================================

    def _find_existing_run_directories(self):
        """
        Finds directories such as:

            performance_logs_1
            performance_logs_2
            performance_logs_3

        Returns:
            [
                (1, "performance_logs_1"),
                (2, "performance_logs_2"),
                ...
            ]
        """

        pattern = re.compile(
            rf"^{re.escape(self.base_log_directory)}_(\d+)$"
        )

        runs = []

        for name in os.listdir("."):

            path = os.path.join(
                ".",
                name
            )

            if not os.path.isdir(path):
                continue

            match = pattern.match(name)

            if match is None:
                continue

            run_index = int(
                match.group(1)
            )

            runs.append(
                (
                    run_index,
                    path
                )
            )

        runs.sort(
            key=lambda item: item[0]
        )

        return runs

    # --------------------------------------------------

    def _create_run_directory(
        self,
        run_index
    ):
        """
        Creates a new benchmark run directory.
        """

        directory = (
            f"{self.base_log_directory}_{run_index}"
        )

        os.makedirs(
            directory,
            exist_ok=False
        )

        print("")
        print("======================================")
        print(
            f"Created NEW benchmark directory: "
            f"{directory}"
        )
        print("======================================")

        return directory

    # --------------------------------------------------

    def _select_log_directory(self):
        """
        Selects the directory that should be used.

        Logic:

        No existing directory:
            -> create performance_logs_1

        Latest directory incomplete:
            -> continue using latest directory

        Latest directory complete:
            -> create next directory
        """

        existing_runs = (
            self._find_existing_run_directories()
        )

        # --------------------------------------------------
        # NO PREVIOUS RUN
        # --------------------------------------------------

        if len(existing_runs) == 0:

            return self._create_run_directory(
                1
            )

        # --------------------------------------------------
        # GET LATEST RUN
        # --------------------------------------------------

        latest_index, latest_directory = (
            existing_runs[-1]
        )

        # --------------------------------------------------
        # LATEST RUN COMPLETE
        # -> CREATE NEW RUN
        # --------------------------------------------------

        if self._is_run_complete(
            latest_directory
        ):

            print("")
            print(
                f"Latest benchmark "
                f"{latest_directory} is COMPLETE."
            )

            return self._create_run_directory(
                latest_index + 1
            )

        # --------------------------------------------------
        # LATEST RUN INCOMPLETE
        # -> RESUME IT
        # --------------------------------------------------

        print("")
        print(
            f"Latest benchmark "
            f"{latest_directory} is INCOMPLETE."
        )

        print(
            "Continuing this benchmark run."
        )

        return latest_directory

    # ==================================================
    # CSV PATH
    # ==================================================

    def _get_csv_path(
        self,
        scan_count,
        directory=None
    ):

        if directory is None:
            directory = self.log_directory

        return os.path.join(
            directory,
            f"scan_{scan_count:02d}.csv"
        )

    # ==================================================
    # CSV COMPLETION CHECK
    # ==================================================

    def _is_csv_complete(
        self,
        directory,
        scan_count
    ):
        """
        A CSV is complete only if it contains a valid
        elapsed_s value >= MEASUREMENT_DURATION_S.

        The PerformanceLogger deliberately writes a final
        elapsed_s = 60.0 entry after successful completion.

        Therefore:

            60.0 -> complete
            59.x -> incomplete
            missing -> incomplete
            corrupted -> incomplete
        """

        filepath = self._get_csv_path(
            scan_count,
            directory
        )

        if not os.path.exists(
            filepath
        ):
            return False

        try:

            maximum_elapsed = None

            with open(
                filepath,
                "r",
                newline=""
            ) as file:

                reader = csv.DictReader(
                    file
                )

                if (
                    reader.fieldnames is None
                    or "elapsed_s"
                    not in reader.fieldnames
                ):
                    return False

                for row in reader:

                    try:

                        elapsed = float(
                            row["elapsed_s"]
                        )

                    except (
                        ValueError,
                        TypeError,
                        KeyError
                    ):
                        continue

                    if (
                        maximum_elapsed is None
                        or elapsed > maximum_elapsed
                    ):
                        maximum_elapsed = elapsed

            if maximum_elapsed is None:
                return False

            return (
                maximum_elapsed
                >= self.MEASUREMENT_DURATION_S
            )

        except (
            OSError,
            csv.Error
        ):

            return False

    # --------------------------------------------------

    def _is_run_complete(
        self,
        directory
    ):
        """
        Returns True only if every benchmark scan count
        has a complete CSV in the directory.
        """

        for scan_count in self.BENCHMARK_SCAN_COUNTS:

            if not self._is_csv_complete(
                directory,
                scan_count
            ):

                return False

        return True

    # ==================================================
    # FIND FIRST INCOMPLETE TEST
    # ==================================================

    def _find_first_incomplete_test(self):
        """
        Searches the current benchmark directory.

        Completed CSV files are skipped.

        The first missing/incomplete CSV determines
        the scan count with which the benchmark resumes.
        """

        print("")
        print("Checking benchmark files...")

        for index, scan_count in enumerate(
            self.BENCHMARK_SCAN_COUNTS
        ):

            complete = (
                self._is_csv_complete(
                    self.log_directory,
                    scan_count
                )
            )

            if complete:

                print(
                    f"scan_{scan_count:02d}.csv"
                    f" -> COMPLETE"
                )

            else:

                print(
                    f"scan_{scan_count:02d}.csv"
                    f" -> MISSING / INCOMPLETE"
                )

                return index

        return None

    # --------------------------------------------------

    def _find_next_incomplete_test(
        self,
        start_index
    ):
        """
        Finds the next incomplete test beginning at
        start_index.

        This also handles unusual situations where a later
        CSV already exists and is complete.
        """

        for index in range(
            start_index,
            len(self.BENCHMARK_SCAN_COUNTS)
        ):

            scan_count = (
                self.BENCHMARK_SCAN_COUNTS[
                    index
                ]
            )

            if not self._is_csv_complete(
                self.log_directory,
                scan_count
            ):

                return index

        return None

    # ==================================================
    # BENCHMARK STATE
    # ==================================================

    def is_finished(self):

        return (
            self.phase == "finished"
        )

    # --------------------------------------------------

    def get_current_scan_count(self):
        """
        Returns the scan count currently being benchmarked.
        """

        return self.BENCHMARK_SCAN_COUNTS[
            self.current_test_index
        ]

    # ==================================================
    # SHOULD PIPELINE PROCESS?
    # ==================================================

    def should_process(self):
        """
        During cooldown the heavy processing pipeline is
        paused.

        During warmup and measurement it runs normally.
        """

        self._update_phase()

        if self.phase == "cooldown":
            return False

        if self.phase == "finished":
            return False

        return True

    # ==================================================
    # PHASE UPDATE
    # ==================================================

    def _update_phase(self):

        if self.phase_start_time is None:
            return

        now = time.perf_counter()

        elapsed = (
            now
            - self.phase_start_time
        )

        # --------------------------------------------------
        # WARMUP -> MEASUREMENT
        # --------------------------------------------------

        if (
            self.phase == "warmup"
            and elapsed >= self.WARMUP_DURATION_S
        ):

            self._start_measurement(
                now
            )

        # --------------------------------------------------
        # COOLDOWN -> NEXT TEST
        # --------------------------------------------------

        elif (
            self.phase == "cooldown"
            and elapsed >= self.COOLDOWN_DURATION_S
        ):

            self._start_next_test(
                now
            )

    # ==================================================
    # START WARMUP
    # ==================================================

    def _start_warmup(
        self,
        now=None
    ):

        if now is None:
            now = time.perf_counter()

        self.phase = "warmup"

        self.phase_start_time = (
            now
        )

        scan_count = (
            self.get_current_scan_count()
        )

        print("")
        print("======================================")
        print(
            f"Starting WARMUP: "
            f"{scan_count} merged scans"
        )
        print(
            f"Duration: "
            f"{self.WARMUP_DURATION_S:.0f} s"
        )
        print("======================================")

    # ==================================================
    # START MEASUREMENT
    # ==================================================

    def _start_measurement(
        self,
        now=None
    ):

        if now is None:
            now = time.perf_counter()

        scan_count = (
            self.get_current_scan_count()
        )

        filepath = self._get_csv_path(
            scan_count
        )

        # IMPORTANT:
        #
        # "w" completely replaces a previous incomplete
        # measurement.
        #
        # We intentionally DO NOT append to an interrupted
        # benchmark.
        self.current_file = open(
            filepath,
            "w",
            newline="",
            buffering=1
        )

        fieldnames = [
            "elapsed_s",
            "scan_count",
            "mode",
            "processed_frames",

            "avg_total_ms",
            "min_total_ms",
            "max_total_ms",

            "avg_merged_points",
            "avg_voxel_points",
            "avg_clipped_points",
            "avg_ground_points",

            "cpu_percent",
            "cpu_temp_c",

            "memory_used_mb",
            "memory_percent",
            "process_memory_mb",
        ]

        self.current_writer = csv.DictWriter(
            self.current_file,
            fieldnames=fieldnames
        )

        self.current_writer.writeheader()

        self.phase = "measurement"

        self.phase_start_time = (
            now
        )

        self.interval_start_time = (
            now
        )

        self._reset_interval_values()

        # Reset psutil CPU baseline
        psutil.cpu_percent(
            interval=None
        )

        print("")
        print("======================================")
        print(
            f"Starting MEASUREMENT: "
            f"{scan_count} merged scans"
        )
        print(
            f"Duration: "
            f"{self.MEASUREMENT_DURATION_S:.0f} s"
        )
        print(
            f"CSV: "
            f"{filepath}"
        )
        print("======================================")

    # ==================================================
    # START COOLDOWN
    # ==================================================

    def _start_cooldown(
        self,
        now=None
    ):

        if now is None:
            now = time.perf_counter()

        scan_count = (
            self.get_current_scan_count()
        )

        if self.current_file is not None:

            self.current_file.flush()
            self.current_file.close()

            self.current_file = None
            self.current_writer = None

        self.phase = "cooldown"

        self.phase_start_time = (
            now
        )

        temperature = (
            self._read_cpu_temperature()
        )

        print("")
        print("======================================")
        print(
            f"Starting COOLDOWN after "
            f"{scan_count} merged scans"
        )
        print(
            f"Duration: "
            f"{self.COOLDOWN_DURATION_S:.0f} s"
        )
        print(
            f"CPU temperature: "
            f"{temperature:.2f} °C"
        )
        print("======================================")

    # ==================================================
    # START NEXT TEST
    # ==================================================

    def _start_next_test(
        self,
        now=None
    ):

        if now is None:
            now = time.perf_counter()

        # --------------------------------------------------
        # SEARCH NEXT INCOMPLETE TEST IN CURRENT RUN
        # --------------------------------------------------

        next_index = (
            self._find_next_incomplete_test(
                self.current_test_index + 1
            )
        )

        # --------------------------------------------------
        # NEXT TEST EXISTS IN CURRENT RUN
        # --------------------------------------------------

        if next_index is not None:

            self.current_test_index = (
                next_index
            )

            self._start_warmup(
                now
            )

            return

        # --------------------------------------------------
        # CURRENT RUN COMPLETE
        # -> CREATE NEW RUN DIRECTORY
        # --------------------------------------------------

        print("")
        print("======================================")
        print("PERFORMANCE BENCHMARK RUN FINISHED")
        print(
            f"Completed directory: "
            f"{self.log_directory}"
        )
        print("======================================")

        # Find current run number
        existing_runs = (
            self._find_existing_run_directories()
        )

        if len(existing_runs) == 0:
            new_run_index = 1
        else:
            latest_run_index, _ = existing_runs[-1]
            new_run_index = latest_run_index + 1

        # Create next run directory
        self.log_directory = (
            self._create_run_directory(
                new_run_index
            )
        )

        # Start new benchmark from scan 3
        self.current_test_index = 0

        print("")
        print("======================================")
        print(
            f"Starting NEW benchmark run: "
            f"{self.log_directory}"
        )
        print(
            f"First scan count: "
            f"{self.get_current_scan_count()}"
        )
        print("======================================")

        self._start_warmup(
            now
        )
    # ==================================================
    # INTERVAL STORAGE
    # ==================================================

    def _reset_interval_values(self):

        self.interval_total_ms = []

        self.interval_merged_points = []
        self.interval_voxel_points = []
        self.interval_clipped_points = []
        self.interval_ground_points = []

        self.interval_mode = None

    # ==================================================
    # CPU TEMPERATURE
    # ==================================================

    def _read_cpu_temperature(self):

        try:

            with open(
                "/sys/class/thermal/thermal_zone0/temp",
                "r"
            ) as file:

                return (
                    float(
                        file.read().strip()
                    )
                    / 1000.0
                )

        except (
            FileNotFoundError,
            ValueError,
            PermissionError
        ):

            return float("nan")

    # ==================================================
    # WRITE ONE INTERVAL
    # ==================================================

    def _write_interval(
        self,
        elapsed
    ):

        if (
            self.current_writer is None
            or len(self.interval_total_ms) == 0
        ):

            return

        cpu_percent = (
            psutil.cpu_percent(
                interval=None
            )
        )

        cpu_temp_c = (
            self._read_cpu_temperature()
        )

        # memory 
        memory = psutil.virtual_memory()

        memory_used_mb = (

            memory.used

            / (1024 * 1024)

        )

        memory_percent = (

            memory.percent

        )

        process = psutil.Process(

            os.getpid()

        )

        process_memory_mb = (

            process.memory_info().rss

            / (1024 * 1024)

        )

        self.current_writer.writerow({

            "elapsed_s":
                round(
                    elapsed,
                    3
                ),

            "scan_count":
                self.get_current_scan_count(),

            "mode":
                self.interval_mode,

            "processed_frames":
                len(
                    self.interval_total_ms
                ),

            "avg_total_ms":
                round(
                    sum(
                        self.interval_total_ms
                    )
                    / len(
                        self.interval_total_ms
                    ),
                    3
                ),

            "min_total_ms":
                round(
                    min(
                        self.interval_total_ms
                    ),
                    3
                ),

            "max_total_ms":
                round(
                    max(
                        self.interval_total_ms
                    ),
                    3
                ),

            "avg_merged_points":
                round(
                    sum(
                        self.interval_merged_points
                    )
                    / len(
                        self.interval_merged_points
                    ),
                    1
                ),

            "avg_voxel_points":
                round(
                    sum(
                        self.interval_voxel_points
                    )
                    / len(
                        self.interval_voxel_points
                    ),
                    1
                ),

            "avg_clipped_points":
                round(
                    sum(
                        self.interval_clipped_points
                    )
                    / len(
                        self.interval_clipped_points
                    ),
                    1
                ),

            "avg_ground_points":
                round(
                    sum(
                        self.interval_ground_points
                    )
                    / len(
                        self.interval_ground_points
                    ),
                    1
                ),

            "cpu_percent":
                round(
                    cpu_percent,
                    2
                ),

            "cpu_temp_c":
                round(
                    cpu_temp_c,
                    2
                ),

            "memory_used_mb":

            round(
                memory_used_mb,
                2
            ),

            "memory_percent":

            round(
                memory_percent,
                2
            ),

            "process_memory_mb":

            round(
                process_memory_mb,
                2
            ),
        })

        self.current_file.flush()

        self._reset_interval_values()

    # ==================================================
    # FRAME LOGGING
    # ==================================================

    def log_frame(
        self,
        mode,
        timings
    ):
        """
        Called after one successfully processed pipeline
        frame.
        """

        now = time.perf_counter()

        # --------------------------------------------------
        # FIRST SUCCESSFUL FRAME
        # --------------------------------------------------

        if self.phase == "waiting":

            self._start_warmup(
                now
            )

            return

        # Update state transitions
        self._update_phase()

        # --------------------------------------------------
        # WARMUP
        # --------------------------------------------------

        if self.phase == "warmup":
            return

        # --------------------------------------------------
        # COOLDOWN / FINISHED
        # --------------------------------------------------

        if self.phase in (
            "cooldown",
            "finished"
        ):
            return

        # --------------------------------------------------
        # MEASUREMENT
        # --------------------------------------------------

        elapsed_test = (
            now
            - self.phase_start_time
        )

        # --------------------------------------------------
        # MEASUREMENT COMPLETE
        # --------------------------------------------------

        if (
            elapsed_test
            >= self.MEASUREMENT_DURATION_S
        ):

            # Important:
            #
            # The final successful measurement row gets an
            # exact elapsed_s = 60.0.
            #
            # This makes restart detection deterministic.
            self._write_interval(
                self.MEASUREMENT_DURATION_S
            )

            self._start_cooldown(
                now
            )

            return

        # --------------------------------------------------
        # MODE NAME
        # --------------------------------------------------

        mode_name = {
            "1": "flow",
            "2": "trajectory"
        }.get(
            mode,
            mode
        )

        self.interval_mode = (
            mode_name
        )

        # --------------------------------------------------
        # STORE FRAME DATA
        # --------------------------------------------------

        self.interval_total_ms.append(
            float(
                timings.get(
                    "total_ms",
                    0.0
                )
            )
        )

        self.interval_merged_points.append(
            int(
                timings.get(
                    "merged_points",
                    0
                )
            )
        )

        self.interval_voxel_points.append(
            int(
                timings.get(
                    "voxel_points",
                    0
                )
            )
        )

        self.interval_clipped_points.append(
            int(
                timings.get(
                    "clipped_points",
                    0
                )
            )
        )

        self.interval_ground_points.append(
            int(
                timings.get(
                    "ground_points",
                    0
                )
            )
        )

        # --------------------------------------------------
        # WRITE EVERY SECOND
        # --------------------------------------------------

        elapsed_interval = (
            now
            - self.interval_start_time
        )

        if (
            elapsed_interval
            >= self.LOG_INTERVAL_S
        ):

            self._write_interval(
                elapsed_test
            )

            self.interval_start_time = (
                now
            )

    # ==================================================
    # CLOSE
    # ==================================================

    def close(self):

        if self.current_file is not None:

            self.current_file.flush()
            self.current_file.close()

            self.current_file = None
            self.current_writer = None