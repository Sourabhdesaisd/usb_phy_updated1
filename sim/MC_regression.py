#//////////////////////////////////////////////////////////////////////////////////////////////////////////////////#
#///////////////////////// Copyright A 2022 Vivartan Technologies., All rights reserved////////////////////////////#
#//////////////////////////////////////////////////////////////////////////////////////////////////////////////////#
#//                                                                                                              //#
#//All works published under Zilla_Gen_0 by Vivartan Technologies is copyrighted by the Association and ownership//# 
#//of all right, title and interest in and to the works remains with Vivartan Technologies. No works or documents//#
#//published under Zilla_Gen_0 by Vivartan Technologies may be reproduced,transmitted or copied without the expre//#
#//-ss written permission of Vivartan Technologies will be considered as a violations of Copyright Act and it may//#
#//lead to legal action.                                                                                         //#
#//////////////////////////////////////////////////////////////////////////////////////////////////////////////////#
#//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
#
#* File Name : frame_formatter_regression.py
#
#* Purpose :
#
#* Creation Date : 24-08-2023
#
#* Last Modified : Sun 14 Jun 2026 11:11:03 AM IST
#
#* Created By :  
#
#///////////////////////////////////////////////////////////////////////////////////////////////////////////////////
#

#!/usr/bin/python


#!/usr/bin/env python
# -*- coding: utf-8 -*-

import os
import sys
import re
import glob
import random
import shutil
import subprocess

from datetime import datetime


# ============================================================
# CONFIGURATION
# ============================================================

XRUN = "xrun"
IMC = "imc"

COMPILE_FILE = "./compile.f"
COV_FILE = "./cov_files/cov_cmd.cf"

COV_WORKDIR = "./cov_work"
COV_SCOPE = "scope"

TOP_MODULE = "top_tb"
COVERAGE_DUT = "phy_top"

UVM_HOME = "CDNS-1.1d"

WAVEFORM_NAMES = [
    "waves.shm",
    "wave.shm"
]


# ============================================================
# USB SPEED CONFIGURATION
# ============================================================

SPEEDS = {
    "LS": (0, "Low-Speed"),
    "FS": (1, "Full-Speed"),
    "HS": (2, "High-Speed-capable / HS after chirp")
}


# ============================================================
# SPEED PROFILES
# ============================================================

SPEED_PROFILES = {
    "ALL": ["LS", "FS", "HS"],
    "LS_FS": ["LS", "FS"],
    "HS": ["HS"],
    "MIXED": ["MIXED"]
}


# ============================================================
# DIRECTORY CREATION
# Python 2 compatible replacement for exist_ok=True
# ============================================================

def ensure_dir(path):

    if not os.path.isdir(path):

        os.makedirs(path)


# ============================================================
# EXECUTABLE CHECK
# Python 2 compatible replacement for shutil.which()
# ============================================================

def executable_exists(program):

    if os.path.dirname(program):

        return (
            os.path.isfile(program)
            and os.access(program, os.X_OK)
        )

    for directory in os.environ.get("PATH", "").split(os.pathsep):

        candidate = os.path.join(directory, program)

        if (
            os.path.isfile(candidate)
            and os.access(candidate, os.X_OK)
        ):

            return True

    return False


# ============================================================
# MAIN
# ============================================================

def main():

    if sys.version_info[0] != 2:

        print "ERROR: This script requires Python 2."
        print "Use: python MC_regression.py testcase.f 1"

        return 1

    if len(sys.argv) < 2:

        print "Usage: python MC_regression.py testcase.f [coverage: 0|1]"

        return 1

    input_file = os.path.abspath(sys.argv[1])

    cov_en = False

    if len(sys.argv) > 2:

        cov_en = sys.argv[2].strip().lower() in [
            "1",
            "yes",
            "true",
            "on"
        ]

    project_root = os.getcwd()

    compile_file = os.path.abspath(COMPILE_FILE)

    cov_file = os.path.abspath(COV_FILE)

    cov_workdir = os.path.abspath(COV_WORKDIR)

    # --------------------------------------------------------
    # Check input files
    # --------------------------------------------------------

    if not os.path.isfile(input_file):

        print "ERROR: Testcase file not found:", input_file

        return 1

    if not os.path.isfile(compile_file):

        print "ERROR: Compile file not found:", compile_file

        return 1

    if not executable_exists(XRUN):

        print "ERROR: xrun not found in PATH."

        return 1

    if cov_en:

        if not os.path.isfile(cov_file):

            print "ERROR: Coverage configuration not found:", cov_file

            return 1

        if not executable_exists(IMC):

            print "ERROR: imc not found in PATH."

            return 1

    # --------------------------------------------------------
    # Read testcase list
    # --------------------------------------------------------

    try:

        tests = discover_tests(input_file)

    except ValueError as error:

        print "ERROR:", error

        return 1

    if not tests:

        print "ERROR: No UVM tests found."

        return 1

    # --------------------------------------------------------
    # Create unique regression directory
    # --------------------------------------------------------

    now = datetime.now()

    date_label = now.strftime("%d_%m")

    regression_id = now.strftime("%Y%m%d_%H%M%S_%f")

    regdir = os.path.join(
        project_root,
        "{}_regression_result_{}".format(
            date_label,
            regression_id
        )
    )

    ensure_dir(regdir)

    # --------------------------------------------------------
    # Coverage directory
    # --------------------------------------------------------

    cov_scope_dir = None

    if cov_en:

        ensure_dir(cov_workdir)

        cov_scope_dir = os.path.join(
            cov_workdir,
            COV_SCOPE
        )

        ensure_dir(cov_scope_dir)

    # --------------------------------------------------------
    # Calculate total runs
    # --------------------------------------------------------

    total_runs = 0

    for test, repeat_count, profile in tests:

        total_runs += (
            repeat_count
            * len(SPEED_PROFILES[profile])
        )

    print ""
    print "================================================"
    print "             USB PHY REGRESSION"
    print "================================================"

    print "Regression ID :", regression_id
    print "Test entries  :", len(tests)
    print "Total runs    :", total_runs

    if cov_en:
        print "Coverage      : ON"
    else:
        print "Coverage      : OFF"

    print "Result folder :", regdir

    print "================================================"
    print ""

    sys.stdout.flush()

    # --------------------------------------------------------
    # Execute all tests
    # --------------------------------------------------------

    results = []

    run_index = 0

    for test, repeat_count, profile in tests:

        speed_list = SPEED_PROFILES[profile]

        for speed_label in speed_list:

            for repetition in range(1, repeat_count + 1):

                run_index += 1

                result = simulate_test(
                    test,
                    profile,
                    speed_label,
                    repetition,
                    cov_en,
                    regdir,
                    regression_id,
                    run_index,
                    total_runs,
                    compile_file,
                    cov_file,
                    cov_workdir,
                    cov_scope_dir,
                    project_root
                )

                results.append(result)

    # --------------------------------------------------------
    # Generate reports and merge coverage
    # --------------------------------------------------------

    merge_rc = report_test(
        results,
        regdir,
        regression_id,
        cov_en,
        cov_scope_dir,
        project_root
    )

    # --------------------------------------------------------
    # Final status
    # --------------------------------------------------------

    passed = 0
    failed = 0

    for item in results:

        if item["status"] == "PASS":
            passed += 1
        else:
            failed += 1

    print ""
    print "================================================"
    print "            FINAL REGRESSION STATUS"
    print "================================================"

    print "TOTAL RUNS :", len(results)
    print "PASSED     :", passed
    print "FAILED     :", failed

    if cov_en:
        print "IMC RETURN CODE :", merge_rc

    print "================================================"

    if failed and merge_rc != 0:
        return 3

    if failed:
        return 1

    if merge_rc != 0:
        return 2

    print ""
    print "REGRESSION COMPLETED SUCCESSFULLY."

    return 0


# ============================================================
# TESTCASE FILE DISCOVERY
#
# Supported formats:
#
# test_name
# test_name repeat_count
# test_name repeat_count SPEED_PROFILE
#
# Examples:
#
# usb_phy_tx_test
# usb_phy_rx_test 2
# usb_phy_cdr_test 2 HS
# usb_phy_reset_test 1 ALL
#
# If profile is omitted, ALL is selected.
# ============================================================

def discover_tests(input_file):

    tests = []

    test_file = open(input_file, "r")

    try:

        for line_number, raw_line in enumerate(test_file, 1):

            line = raw_line.split("#", 1)[0].strip()

            if not line:
                continue

            parts = line.split()

            if len(parts) < 1 or len(parts) > 3:

                raise ValueError(
                    "{}:{}: Invalid testcase format".format(
                        input_file,
                        line_number
                    )
                )

            test_name = parts[0]

            repeat_count = 1

            profile = "ALL"

            if len(parts) == 2:

                second = parts[1].upper()

                if second in SPEED_PROFILES:

                    profile = second

                else:

                    if not parts[1].isdigit():

                        raise ValueError(
                            "{}:{}: Invalid repeat count".format(
                                input_file,
                                line_number
                            )
                        )

                    repeat_count = int(parts[1])

            elif len(parts) == 3:

                repeat_text = parts[1]

                profile = parts[2].upper()

                if not repeat_text.isdigit():

                    raise ValueError(
                        "{}:{}: Repeat count must be an integer".format(
                            input_file,
                            line_number
                        )
                    )

                repeat_count = int(repeat_text)

            if repeat_count < 1:

                raise ValueError(
                    "{}:{}: Repeat count must be positive".format(
                        input_file,
                        line_number
                    )
                )

            if profile not in SPEED_PROFILES:

                raise ValueError(
                    "{}:{}: Invalid profile '{}'. "
                    "Use ALL, LS_FS, HS or MIXED.".format(
                        input_file,
                        line_number,
                        profile
                    )
                )

            tests.append(
                (
                    test_name,
                    repeat_count,
                    profile
                )
            )

    finally:

        test_file.close()

    return tests


# ============================================================
# SPEED ARGUMENT GENERATION
# ============================================================

def make_speed_args(test, speed_label):

    extra_args = []

    if speed_label == "MIXED":

        # Initial capability is FS.
        # The test itself performs legal speed transitions.

        speed_arg = 1

        display = (
            "MIXED "
            "(internal speed selection, initial FS capability)"
        )

    else:

        speed_arg, long_name = SPEEDS[speed_label]

        display = "{} (USB_SPEED={})".format(
            long_name,
            speed_arg
        )

    # --------------------------------------------------------
    # Data-rate clock test specific argument
    # --------------------------------------------------------

    if (
        test == "usb_phy_tx_data_rate_clk_test"
        and speed_label != "MIXED"
    ):

        role_by_speed = {
            0: "LS_ONLY",
            1: "FS_ONLY",
            2: "HS_CAPABLE"
        }

        extra_args.append(
            "+USB_DEVICE_CLASS={}".format(
                role_by_speed[speed_arg]
            )
        )

    return speed_arg, display, extra_args


# ============================================================
# WAVEFORM SIGNATURE
# ============================================================

def get_path_signature(path):

    if not os.path.exists(path):
        return None

    try:

        stat_result = os.stat(path)

        return (
            stat_result.st_mtime,
            stat_result.st_size
        )

    except OSError:

        return None


# ============================================================
# SAVE WAVEFORM
# ============================================================

def move_waveforms(project_root, simdir, previous_signatures, seed):

    for waveform_name in WAVEFORM_NAMES:

        source = os.path.join(
            project_root,
            waveform_name
        )

        if not os.path.exists(source):
            continue

        current_signature = get_path_signature(source)

        if current_signature == previous_signatures.get(waveform_name):
            continue

        destination = os.path.join(
            simdir,
            waveform_name
        )

        if os.path.exists(destination):

            destination = os.path.join(
                simdir,
                "wave_{}_{}".format(seed, waveform_name)
            )

        try:

            shutil.move(
                source,
                destination
            )

            print "Waveform saved:", destination

        except Exception as error:

            print "WARNING: Could not move waveform:", error

    sys.stdout.flush()


# ============================================================
# UVM SUMMARY CHECK
# ============================================================

def get_uvm_summary_count(log_content, summary_name):

    pattern = (
        r"\b{}\s*:\s*(\d+)\b".format(
            re.escape(summary_name)
        )
    )

    matches = re.findall(
        pattern,
        log_content,
        re.IGNORECASE
    )

    if not matches:
        return None

    return int(matches[-1])


# ============================================================
# COVERAGE DATABASE CHECK
# ============================================================

def check_coverage_database(covtest, cov_scope_dir):

    coverage_dir = os.path.join(
        cov_scope_dir,
        covtest
    )

    ucd_files = []

    if not os.path.isdir(coverage_dir):

        return coverage_dir, ucd_files

    for root, directories, files in os.walk(coverage_dir):

        for filename in files:

            if filename.lower().endswith(".ucd"):

                ucd_files.append(
                    os.path.join(root, filename)
                )

    return coverage_dir, ucd_files


# ============================================================
# RUN ONE UVM TEST
# ============================================================

def simulate_test(
    test,
    profile,
    speed_label,
    repetition,
    cov_en,
    regdir,
    regression_id,
    run_index,
    total_runs,
    compile_file,
    cov_file,
    cov_workdir,
    cov_scope_dir,
    project_root
):

    # --------------------------------------------------------
    # Generate seed
    # --------------------------------------------------------

    seed = random.SystemRandom().randint(
        1,
        99999
    )

    speed_arg, speed_display, extra_args = make_speed_args(
        test,
        speed_label
    )

    # --------------------------------------------------------
    # Unique run name
    # --------------------------------------------------------

    safe_test = re.sub(
        r"[^A-Za-z0-9_]",
        "_",
        test
    )

    run_tag = (
        "test_{}_{}_{}_{}_rep{}_seed{}".format(
            regression_id,
            run_index,
            safe_test,
            speed_label,
            repetition,
            seed
        )
    )

    simdir = os.path.join(
        regdir,
        run_tag
    )

    ensure_dir(simdir)

    log_path = os.path.join(
        simdir,
        "xrun.log"
    )

    print ""
    print "[{}/{}] RUN".format(
        run_index,
        total_runs
    )

    print "Test       :", test
    print "Profile    :", profile
    print "Speed      :", speed_display
    print "Seed       :", seed
    print "Repeat     :", repetition

    sys.stdout.flush()

    # --------------------------------------------------------
    # Capture waveform state before simulation
    # --------------------------------------------------------

    previous_signatures = {}

    for waveform_name in WAVEFORM_NAMES:

        waveform_path = os.path.join(
            project_root,
            waveform_name
        )

        previous_signatures[waveform_name] = (
            get_path_signature(waveform_path)
        )

    # --------------------------------------------------------
    # Build Xcelium command
    # --------------------------------------------------------

    cmd = [

        XRUN,

        "-64bit",
        "-uvm",
        "-sv",

        "-timescale",
        "1ps/1fs",

        "-access",
        "+rwc",

        "-f",
        compile_file,

        "-top",
        TOP_MODULE,

        "-svseed",
        str(seed),

        "+UVM_TESTNAME={}".format(test),

        "+USB_SPEED={}".format(speed_arg),

        "+define+UVM_REPORT_DISABLE_FILE_LINE",

        "-uvmhome",
        UVM_HOME

    ]

    cmd.extend(extra_args)

    # --------------------------------------------------------
    # Add coverage configuration
    # --------------------------------------------------------

    covtest = None
    coverage_dir = None
    coverage_file_count = 0

    if cov_en:

        covtest = run_tag

        cmd.extend([

            "-coverage",
            "all",

            "-covdut",
            COVERAGE_DUT,

            "-covworkdir",
            cov_workdir,

            "-covtest",
            covtest,

            "-covoverwrite",

            "-covfile",
            cov_file

        ])

    # --------------------------------------------------------
    # Add simulation log
    # --------------------------------------------------------

    cmd.extend([
        "-l",
        log_path
    ])

    print "Command:"
    print " ".join(cmd)

    sys.stdout.flush()

    # --------------------------------------------------------
    # Run Xcelium
    # --------------------------------------------------------

    try:

        return_code = subprocess.call(
            cmd,
            cwd=project_root
        )

    except OSError as error:

        return_code = 127

        log_file = open(log_path, "w")

        log_file.write(
            "Failed to launch xrun: {}\n".format(error)
        )

        log_file.close()

    # --------------------------------------------------------
    # Save waveform
    # --------------------------------------------------------

    move_waveforms(
        project_root,
        simdir,
        previous_signatures,
        seed
    )

    # --------------------------------------------------------
    # Read simulation log
    # --------------------------------------------------------

    log_content = ""

    try:

        log_file = open(log_path, "r")

        log_content = log_file.read()

        log_file.close()

    except IOError:

        print "WARNING: Could not read:", log_path

    # --------------------------------------------------------
    # Check UVM summary
    # --------------------------------------------------------

    uvm_errors = get_uvm_summary_count(
        log_content,
        "UVM_ERROR"
    )

    uvm_fatals = get_uvm_summary_count(
        log_content,
        "UVM_FATAL"
    )

    has_uvm_summary = (
        uvm_errors is not None
        and uvm_fatals is not None
    )

    # --------------------------------------------------------
    # Check coverage data
    # --------------------------------------------------------

    if cov_en:

        coverage_dir, ucd_files = check_coverage_database(
            covtest,
            cov_scope_dir
        )

        coverage_file_count = len(ucd_files)

    # --------------------------------------------------------
    # Determine PASS / FAIL
    # --------------------------------------------------------

    failure_reasons = []

    if return_code != 0:

        failure_reasons.append(
            "Xcelium return code {}".format(return_code)
        )

    if not has_uvm_summary:

        failure_reasons.append(
            "UVM summary missing"
        )

    else:

        if uvm_errors != 0:

            failure_reasons.append(
                "UVM_ERROR={}".format(uvm_errors)
            )

        if uvm_fatals != 0:

            failure_reasons.append(
                "UVM_FATAL={}".format(uvm_fatals)
            )

    if cov_en and coverage_file_count == 0:

        failure_reasons.append(
            "Coverage UCD file missing"
        )

    if failure_reasons:

        status = "FAIL"

        reason = "; ".join(failure_reasons)

    else:

        status = "PASS"

        reason = "None"

    # --------------------------------------------------------
    # Print result
    # --------------------------------------------------------

    print ""
    print "[{}/{}] {}".format(
        run_index,
        total_runs,
        status
    )

    print "Test       :", test
    print "Speed      :", speed_label
    print "Seed       :", seed
    print "Xrun RC    :", return_code
    print "UVM_ERROR  :", uvm_errors
    print "UVM_FATAL  :", uvm_fatals

    if cov_en:

        print "UCD files  :", coverage_file_count

    if status == "FAIL":

        print "Reason     :", reason

    print "Log        :", log_path

    sys.stdout.flush()

    # --------------------------------------------------------
    # Return result
    # --------------------------------------------------------

    return {

        "test": test,

        "profile": profile,

        "speed": speed_label,

        "speed_arg": speed_arg,

        "seed": seed,

        "repeat": repetition,

        "run_tag": run_tag,

        "status": status,

        "reason": reason,

        "return_code": return_code,

        "uvm_errors": uvm_errors,

        "uvm_fatals": uvm_fatals,

        "log": log_path,

        "covtest": covtest,

        "coverage_dir": coverage_dir,

        "coverage_file_count": coverage_file_count

    }


# ============================================================
# TCL QUOTING
# ============================================================

def tcl_quote(value):

    value = os.path.abspath(value)

    value = value.replace("\\", "/")

    value = value.replace('"', '\\"')

    return '"{}"'.format(value)


# ============================================================
# GENERATE IMC MERGE SCRIPT
# ============================================================

def generate_imc_script(
    passing_results,
    regdir,
    regression_id,
    cov_scope_dir
):

    merged_name = "cov_merged_{}".format(
        regression_id
    )

    merged_db = os.path.join(
        cov_scope_dir,
        merged_name
    )

    report_txt = os.path.join(
        regdir,
        "cov_report.txt"
    )

    uncovered_report = os.path.join(
        regdir,
        "cov_uncovered_report.txt"
    )

    html_report = os.path.join(
        regdir,
        "cov_report_html"
    )

    # --------------------------------------------------------
    # Input coverage run names
    # --------------------------------------------------------

    run_names = []

    for item in passing_results:

        run_names.append(
            item["covtest"]
        )

    # --------------------------------------------------------
    # Merge command
    # --------------------------------------------------------

    commands = []

    commands.append(
        "merge -overwrite -out {} {}".format(
            merged_name,
            " ".join(run_names)
        )
    )

    # --------------------------------------------------------
    # Load merged database
    # --------------------------------------------------------

    commands.append(
        "load -run {}".format(
            tcl_quote(merged_db)
        )
    )

    # --------------------------------------------------------
    # Detailed text report
    # --------------------------------------------------------

    commands.append(
        "report -detail -all -text -out {}".format(
            tcl_quote(report_txt)
        )
    )

    # --------------------------------------------------------
    # Uncovered coverage report
    # --------------------------------------------------------

    commands.append(
        "report -detail -uncovered -text -out {}".format(
            tcl_quote(uncovered_report)
        )
    )

    # --------------------------------------------------------
    # HTML report
    # --------------------------------------------------------

    commands.append(
        "report -detail -html -out {}".format(
            tcl_quote(html_report)
        )
    )

    script_path = os.path.join(
        regdir,
        "cov_merge.cmd"
    )

    script_file = open(
        script_path,
        "w"
    )

    script_file.write(
        "\n".join(commands) + "\n"
    )

    script_file.close()

    return {

        "script": script_path,

        "merged_db": merged_db,

        "detail": report_txt,

        "uncovered": uncovered_report,

        "html": html_report

    }


# ============================================================
# REGRESSION REPORT
# ============================================================

def report_test(
    results,
    regdir,
    regression_id,
    cov_en,
    cov_scope_dir,
    project_root
):

    report_path = os.path.join(
        regdir,
        "regression_summary.log"
    )

    passed = 0
    failed = 0

    for item in results:

        if item["status"] == "PASS":
            passed += 1
        else:
            failed += 1

    # --------------------------------------------------------
    # Write summary report
    # --------------------------------------------------------

    report_file = open(
        report_path,
        "w"
    )

    report_file.write(
        "USB PHY REGRESSION RESULTS\n"
    )

    report_file.write(
        "==========================\n\n"
    )

    report_file.write(
        "REGRESSION ID : {}\n".format(regression_id)
    )

    report_file.write(
        "TOTAL RUNS    : {}\n".format(len(results))
    )

    report_file.write(
        "PASSED        : {}\n".format(passed)
    )

    report_file.write(
        "FAILED        : {}\n\n".format(failed)
    )

    report_file.write(
        "TEST DETAILS\n"
    )

    report_file.write(
        "------------\n"
    )

    for item in results:

        report_file.write(

            "{status} test={test} "
            "profile={profile} "
            "speed={speed} "
            "USB_SPEED={speed_arg} "
            "repeat={repeat} "
            "seed={seed} "
            "UVM_ERROR={uvm_errors} "
            "UVM_FATAL={uvm_fatals} "
            "reason={reason} "
            "log={log}\n".format(**item)

        )

        if item["covtest"]:

            report_file.write(
                "  COVTEST={} UCD_FILES={}\n".format(
                    item["covtest"],
                    item["coverage_file_count"]
                )
            )

    report_file.close()

    # --------------------------------------------------------
    # Print summary
    # --------------------------------------------------------

    report_file = open(
        report_path,
        "r"
    )

    print ""
    print report_file.read()

    report_file.close()

    # --------------------------------------------------------
    # Skip merge if coverage disabled
    # --------------------------------------------------------

    if not cov_en:

        print "Coverage disabled. IMC merge skipped."

        return 0

    # --------------------------------------------------------
    # Select only passing tests with coverage data
    # --------------------------------------------------------

    passing_results = []

    for item in results:

        if (
            item["status"] == "PASS"
            and item["coverage_file_count"] > 0
        ):

            passing_results.append(item)

    if not passing_results:

        print "ERROR: No successful coverage databases found."

        return 2

    print ""
    print "================================================"
    print "              IMC COVERAGE MERGE"
    print "================================================"

    print "Passing coverage runs :", len(passing_results)

    print "Coverage scope        :", cov_scope_dir

    # --------------------------------------------------------
    # Generate IMC command file
    # --------------------------------------------------------

    merge_info = generate_imc_script(
        passing_results,
        regdir,
        regression_id,
        cov_scope_dir
    )

    print "IMC command file:", merge_info["script"]

    # --------------------------------------------------------
    # Launch IMC
    # --------------------------------------------------------

    try:

        merge_rc = subprocess.call(
            [
                IMC,
                "-exec",
                merge_info["script"]
            ],
            cwd=project_root
        )

    except OSError as error:

        print "ERROR: Could not launch IMC:", error

        return 2

    # --------------------------------------------------------
    # Check merge status
    # --------------------------------------------------------

    if merge_rc != 0:

        print "ERROR: IMC returned code:", merge_rc

        return 2

    if not os.path.isdir(merge_info["merged_db"]):

        print "ERROR: Merged coverage database not found."

        return 2

    if not os.path.isfile(merge_info["detail"]):

        print "ERROR: Detailed coverage report not found."

        return 2

    print ""
    print "IMC COVERAGE MERGE COMPLETED."

    print "Merged database :", merge_info["merged_db"]

    print "Detailed report :", merge_info["detail"]

    print "Uncovered report:", merge_info["uncovered"]

    print "HTML report     :", merge_info["html"]

    return 0


# ============================================================
# ENTRY POINT
# ============================================================

if __name__ == "__main__":

    exit_code = main()

    sys.exit(exit_code)

