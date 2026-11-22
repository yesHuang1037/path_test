#!/usr/bin/env python3
"""Run C++ benchmarks, summarize saved results, or inspect any historical run.

No map configuration files are needed. Use --map and --resolution to change maps.
Python performs orchestration/reporting; algorithm timing is measured inside C++.
"""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
STAGES = ("initialize_ms", "cost_map_ms", "search_ms", "simplify_ms", "optimize_ms", "validate_ms", "total_ms")
STAGE_NAMES = dict(zip(STAGES, ("初始化", "代价地图", "路径搜索", "路径化简", "轨迹优化", "结果验证", "单例总耗时")))
FAILURE_NAMES = {
    "frontend_failure": "前端未找到路径", "iteration_limit": "迭代次数达到上限",
    "time_limit": "计算时间达到上限", "backend_failure": "轨迹优化失败",
    "sampling_failure": "轨迹采样失败", "input_invalid": "输入无效",
    "validation_failure": "结果验证失败", "exception": "程序异常",
}


def write_json(path, data):
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temp.replace(path)


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be a finite positive number")
    return number


def nonnegative(value):
    number = int(value)
    if number < 0:
        raise argparse.ArgumentTypeError("must be nonnegative")
    return number


def seed_value(value):
    number = int(value)
    if not 0 <= number <= 0xFFFFFFFF:
        raise argparse.ArgumentTypeError("must be between 0 and 4294967295")
    return number


def random_suite(value):
    if value != "random":
        raise argparse.ArgumentTypeError("压力测试只支持 --suite random；固定示例请使用手动演示：./build/play --suite existing")
    return value


def digest(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(block)
    return result.hexdigest()


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_rows(directory):
    path = directory / "results.csv"
    if not path.exists():
        return []
    with path.open(newline="", encoding="utf-8") as stream:
        rows = []
        for row in csv.DictReader(stream):
            # A terminated process can leave its last CSV row incomplete.
            try:
                valid = (None not in row and all(value is not None for value in row.values())
                         and row["passed"] in ("0", "1") and int(row["case_id"]) > 0
                         and math.isfinite(float(row["total_ms"])))
            except (KeyError, TypeError, ValueError):
                valid = False
            if valid:
                rows.append(row)
        return rows


def read_records(directory, case_ids=None):
    manifest_path = directory / "manifest.json"
    version = read_json(manifest_path).get("format_version", 1) if manifest_path.exists() else 1
    if version not in (1, 2):
        raise ValueError(f"Unsupported result format version: {version}")
    records, seen = {}, set()

    def collect(record, expected_id=None):
        if not isinstance(record, dict):
            raise ValueError("Saved record must be a JSON object")
        case_id = record.get("case_id")
        if type(case_id) is not int or case_id <= 0 or (expected_id is not None and case_id != expected_id):
            raise ValueError(f"Invalid saved case ID: {case_id}")
        if case_id in seen:
            raise ValueError(f"Duplicate saved case ID: {case_id}")
        seen.add(case_id)
        if any(not isinstance(record.get(field), list) for field in ("front", "path", "corridors", "motion")):
            raise ValueError(f"Case {case_id} has invalid trajectory data")
        if case_ids is None or case_id in case_ids:
            records[case_id] = record

    if version == 2:
        path = directory / "records.jsonl"
        if not path.is_file():
            raise ValueError("Missing records.jsonl")
        with path.open("rb") as stream:
            for line_number, line in enumerate(stream, 1):
                try:
                    record = json.loads(line)
                except (json.JSONDecodeError, UnicodeDecodeError) as error:
                    if not line.endswith(b"\n"):
                        break
                    raise ValueError(f"Invalid records.jsonl line {line_number}: {error}") from error
                collect(record)
    else:
        for path in (directory / "cases").glob("*.json"):
            collect(read_json(path), int(path.stem))
    if case_ids is not None:
        missing = case_ids - records.keys()
        if missing:
            raise ValueError(f"Cases have no saved result: {sorted(missing)} (run may be incomplete)")
    return records


def validate_records(directory, rows):
    case_ids = {int(row["case_id"]) for row in rows}
    if len(case_ids) != len(rows):
        raise ValueError("Duplicate case IDs in results.csv")
    if not rows and not (directory / "records.jsonl").exists() and not (directory / "cases").exists():
        return {}
    records = read_records(directory, case_ids)
    for row in rows:
        record = records[int(row["case_id"])]
        for field in ("group", "backend", "passed", "reason"):
            if str(record.get(field)) != row[field]:
                raise ValueError(f"Case {row['case_id']} disagrees with results.csv: {field}")
    return records


def slow_image_cases(rows, records, count, passed=None):
    def has_path(record):
        return any(sum(math.isfinite(point["x"]) and math.isfinite(point["y"]) for point in record[field]) >= 2
                   for field in ("front", "path"))
    return sorted((row for row in rows if (passed is None or row["passed"] == str(int(passed)))
                   and has_path(records[int(row["case_id"])])),
                  key=lambda row: (-float(row["total_ms"]), int(row["case_id"])))[:count]


def summarize_images(directory, manifest, rows, records, finalize):
    if "slow_image_count" not in manifest:
        return
    grouped = manifest.get("image_selection_version", 1) == 2
    groups = (True, False) if grouped else (None,)
    candidates = [(passed, row) for passed in groups
                  for row in slow_image_cases(rows, records, manifest["slow_image_count"], passed)]
    def image_path(passed, row):
        group = ("success/" if passed else "failure/") if grouped else ""
        return f"slowest/{group}case_{row['case_id']}.png"
    expected = {image_path(passed, row) for passed, row in candidates}
    image_directory = directory / "slowest"
    try:
        if finalize and image_directory.is_dir():
            for path in image_directory.rglob("case_*.png"):
                if path.relative_to(directory).as_posix() not in expected:
                    path.unlink()
            for path in image_directory.rglob("*.tmp.png"):
                path.unlink()
        images = []
        manifest["slow_images"] = images
        ranks = {passed: 0 for passed in groups}
        for passed, row in candidates:
            relative = image_path(passed, row)
            if (directory / relative).is_file():
                ranks[passed] += 1
                item = dict(rank=ranks[passed], case_id=int(row["case_id"]), total_ms=float(row["total_ms"]), path=relative)
                if grouped:
                    item["passed"] = passed
                images.append(item)
            elif manifest["status"] == "complete":
                raise ValueError(f"Missing slow-case image: {relative}")
    except (OSError, ValueError) as error:
        manifest["image_error"] = str(error)
    if manifest.get("image_error") and manifest["status"] == "complete":
        manifest["status"] = "failed"


def selected_cases(inputs, args, rows):
    cases = inputs["cases"]
    if args.failed_only:
        failed = {int(row["case_id"]) for row in rows if row["passed"] == "0"}
        cases = [case for case in cases if case["id"] in failed]
    if args.case_id:
        cases = [case for case in cases if case["id"] == args.case_id]
    if args.from_case is not None:
        cases = [case for case in cases if case["id"] >= args.from_case]
    if not cases:
        raise ValueError("No matching cases; check --case-id, --from-case, and --failed-only")
    return cases


def summarize(directory, manifest, *, finalize_images=False):
    rows = read_rows(directory)
    manifest.pop("report_error", None)
    try:
        if manifest["status"] in ("complete", "incomplete") and manifest.get("expected_cases", len(rows)) != len(rows):
            raise ValueError("Completed case count disagrees with manifest.json")
        records = validate_records(directory, rows)
        summarize_images(directory, manifest, rows, records, finalize_images)
    except (ValueError, OSError, KeyError) as error:
        manifest["status"] = "incomplete"
        manifest["report_error"] = str(error)
    inputs = None
    inputs_path = directory / "inputs.json"
    if inputs_path.exists():
        inputs = read_json(inputs_path)
        manifest["seed"] = int(inputs["seed"])
        manifest["parameters"] = {k: v for k, v in inputs.items() if k != "cases"}
        manifest["timing_version"] = inputs.get("timing_version", 1)
    passed = sum(row["passed"] == "1" for row in rows)
    rate = f"{100*passed/len(rows):.2f}%" if rows else "—"
    planned = manifest.get("expected_cases", "未知")
    if inputs is not None:
        planned = len(manifest.get("requested_case_ids", inputs["cases"]))
    mixed = any(row["group"] != "random" for row in rows)
    if inputs is not None:
        requested = set(manifest.get("requested_case_ids", [case["id"] for case in inputs["cases"]]))
        mixed = mixed or any(case["group"] != "random" for case in inputs["cases"] if case["id"] in requested)
    report = ["# 测试报告", "", "## 测试概况", "",
        "测试内容：历史混合测试，包含非随机示例。" if mixed else "测试内容：随机起终点规划。",
        f"运行状态：{manifest['status']}；地图：{manifest.get('original_map', 'map.png')}；种子：{manifest.get('seed', '未知')}。", "",
        "| 计划数量 | 完成数量 | 成功数 | 失败数 | 成功率 |", "| ---: | ---: | ---: | ---: | ---: |",
        f"| {planned} | {len(rows)} | {passed} | {len(rows)-passed} | {rate} |", "",
        "单位为 ms，成功与失败分别统计；未执行阶段不按零耗时计入统计。",
        "单例总耗时已扣除初始化耗时；初始化仍单独记录。" if manifest.get("timing_version", 1) == 2
        else "历史计时口径：单例总耗时包含初始化，保留原始数值。",
        "总耗时不含读图、绘图、等待和结果写盘。", ""]
    for outcome, name in (("1", "成功"), ("0", "失败")):
        selected = [row for row in rows if row["passed"] == outcome]
        report += [f"## {name}样例阶段耗时", "",
            "| 阶段 | 次数 | 累计 ms | 平均 ms | P95 ms | 最大 ms |", "| --- | ---: | ---: | ---: | ---: | ---: |"]
        for stage in STAGES:
            values = sorted(float(row[stage]) for row in selected if row.get(stage, "") != "")
            if values:
                total = sum(values)
                report.append(f"| {STAGE_NAMES[stage]} | {len(values)} | {total:.3f} | {total/len(values):.3f} | {values[math.ceil(.95*len(values))-1]:.3f} | {values[-1]:.3f} |")
            else:
                report.append(f"| {STAGE_NAMES[stage]} | 0 | — | — | — | — |")
        report.append("")
    reasons = {}
    for row in rows:
        if row["passed"] == "0":
            reason = FAILURE_NAMES.get(row["reason"].split(":", 1)[0], "其他失败")
            reasons[reason] = reasons.get(reason, 0) + 1
    report += ["", "## 失败原因", ""]
    if reasons:
        report += ["| 原因 | 数量 |", "| --- | ---: |"]
        report += [f"| {reason} | {count} |" for reason, count in sorted(reasons.items())]
    else:
        report.append("无失败样例。" if rows else "尚无已完成样例。")
    if manifest.get("report_error"):
        report += ["", f"记录完整性错误：{manifest['report_error']}"]
    record_location = "records.jsonl" if manifest.get("format_version", 1) == 2 else "cases/"
    report += ["", f"逐例结果见 results.csv；原始轨迹与记录见 {record_location}。", ""]
    if "slow_image_count" in manifest:
        by_id = {int(row["case_id"]): row for row in rows}
        images = [image for image in manifest.get("slow_images", []) if image["case_id"] in by_id]
        if images:
            grouped = manifest.get("image_selection_version", 1) == 2
            for outcome, title in (("1", "最慢成功样例"), ("0", "最慢失败样例")) if grouped else ((None, "历史慢样例（成功和失败共同排名）"),):
                selected_images = [image for image in images if outcome is None or by_id[image["case_id"]]["passed"] == outcome]
                report += [f"{title}（有路径）：", ""]
                for image in selected_images:
                    state = "成功" if by_id[image["case_id"]]["passed"] == "1" else "失败"
                    report.append(f"- [样例 {image['case_id']}]({image['path']})：{image['total_ms']:.3f} ms，{state}。")
                if not selected_images:
                    report.append("暂无可保存的路径图片。")
                report.append("")
            report += ["", "图片：绿线为前端路径，红线为优化轨迹；绿色起点，蓝色终点及走廊。", ""]
        else:
            report += ["慢样例图片保存已关闭。" if manifest["slow_image_count"] == 0 else "暂无可保存的路径图片。", ""]
    if manifest.get("image_error"):
        report += [f"图片保存错误：{manifest['image_error']}", ""]
    (directory / "summary.md").write_text("\n".join(report), encoding="utf-8")
    manifest["completed_cases"] = len(rows)
    return rows


def replay(directory, inputs, cases):
    records = read_records(directory, {case["id"] for case in cases})
    # Optional GUI dependency; automatic runs and reporting use the standard library only.
    import cv2
    import numpy as np
    image = cv2.imread(str(directory / "map.png"), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError("Saved map cannot be read")
    resolution = inputs["resolution"]
    def point(x, y):
        return round(x/resolution), round(y/resolution)
    try:
        for case in cases:
            record = records[case["id"]]
            canvas = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
            for box in record["corridors"]:
                cv2.rectangle(canvas, point(box[0], box[1]), point(box[2], box[3]), (255, 0, 0), 1)
            for kind, color in (("front", (0, 128, 0)), ("path", (0, 0, 192))):
                points = np.array([point(p["x"], p["y"]) for p in record[kind] if math.isfinite(p["x"]) and math.isfinite(p["y"])], dtype=np.int32)
                if len(points) > 1:
                    cv2.polylines(canvas, [points], False, color, 1, cv2.LINE_AA)
            for item in case.get("items", []):
                norm = math.hypot(item["vx"], item["vy"])
                if item["use_velocity"] and norm:
                    cv2.arrowedLine(canvas, point(item["x"], item["y"]), point(item["x"]+item["vx"]/norm, item["y"]+item["vy"]/norm), (0, 160, 160), 1)
            for i in range(0, len(record.get("motion", [])), 100):
                motion = record["motion"][i]
                position = record["path"][i]
                norm = math.hypot(motion["vx"], motion["vy"])
                if norm > 1e-6:
                    cv2.arrowedLine(canvas, point(position["x"], position["y"]),
                        point(position["x"]+.5*motion["vx"]/norm, position["y"]+.5*motion["vy"]/norm), (0, 160, 160), 1)
            for key, color in (("start", (0, 200, 0)), ("end", (255, 0, 0))):
                cv2.circle(canvas, point(case[key+"_x"], case[key+"_y"]), 3, color, -1)
            scale = min(2, 1200/canvas.shape[1], 800/canvas.shape[0])
            canvas = cv2.resize(canvas, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
            label = f"case {case['id']} {record['reason']} {record['total_ms']:.3f} ms (saved)"
            cv2.putText(canvas, label, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 0, 0), 1)
            print(label, flush=True)
            cv2.imshow("benchmark replay", canvas)
            while True:
                key = cv2.waitKey(50)
                if key >= 0:
                    if key & 255 in (27, ord("q"), ord("Q")):
                        return 0
                    break
                try:
                    if cv2.getWindowImageRect("benchmark replay")[2] <= 0:
                        return 0
                except cv2.error:
                    return 0
    finally:
        cv2.destroyAllWindows()
    return 0


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument("--executable", type=Path, default=ROOT / "build/play")
    result.add_argument("--map", type=Path)
    result.add_argument("--resolution", type=positive)
    result.add_argument("--count", type=nonnegative)
    result.add_argument("--seed", type=seed_value)
    result.add_argument("--suite", type=random_suite, choices=("random",), help="compatibility option; new pressure tests always use random")
    result.add_argument("--output-dir", type=Path)
    result.add_argument("--slow-images", type=nonnegative, default=5, help="save up to N slowest cases with paths per outcome (default: 5 success + 5 failure; 0 disables)")
    mode = result.add_mutually_exclusive_group()
    mode.add_argument("--rerun", type=Path, help="rerun saved inputs; opens manual demo unless --headless")
    mode.add_argument("--replay", type=Path, help="view original saved paths without solving")
    mode.add_argument("--summarize", type=Path, help="regenerate the report for an existing run")
    result.add_argument("--headless", action="store_true", help="rerun without windows")
    result.add_argument("--case-id", type=positive_id)
    result.add_argument("--from-case", type=positive_id)
    result.add_argument("--failed-only", action="store_true")
    result.add_argument("--max-iterations", type=positive_id)
    result.add_argument("--time-limit", type=positive)
    result.add_argument("--max-speed", type=positive)
    result.add_argument("--max-acc", type=positive)
    return result


def positive_id(value):
    number = int(value)
    if number < 1:
        raise argparse.ArgumentTypeError("must be at least 1")
    return number


def main(argv=None):
    args = parser().parse_args(argv)
    if args.summarize:
        directory = args.summarize.resolve()
        manifest = read_json(directory / "manifest.json")
        summarize(directory, manifest)
        write_json(directory / "manifest.json", manifest)
        print(directory / "summary.md")
        return 2 if manifest["status"] == "incomplete" or manifest.get("image_error") else 0
    source = args.rerun or args.replay
    inputs, selected = None, None
    if source:
        if any(value is not None for value in (args.map, args.resolution, args.count, args.seed, args.suite, args.max_iterations, args.time_limit, args.max_speed, args.max_acc)):
            raise ValueError("Historical modes use saved inputs and parameters; do not pass new map/seed/solver options")
        source = source.resolve()
        manifest_source = read_json(source / "manifest.json")
        if digest(source / "map.png") != manifest_source["map_sha256"]:
            raise ValueError("Saved map checksum mismatch")
        inputs = read_json(source / "inputs.json")
        if manifest_source.get("inputs_sha256") and digest(source / "inputs.json") != manifest_source["inputs_sha256"]:
            raise ValueError("Saved inputs checksum mismatch")
        selected = selected_cases(inputs, args, read_rows(source))
        if args.replay:
            return replay(source, inputs, selected)
    elif args.failed_only:
        raise ValueError("--failed-only requires --rerun or --replay")
    if not source and args.from_case is not None:
        raise ValueError("--from-case is for historical modes")
    executable = args.executable.resolve()
    if not executable.is_file():
        raise ValueError(f"C++ executable missing: {executable}; build with cmake first")
    map_path = source / "map.png" if source else (args.map or ROOT / "images/rmuc2025.png").resolve()
    if not map_path.is_file():
        raise ValueError(f"Map missing: {map_path}")
    directory = (args.output_dir or ROOT / "benchmark-results" / datetime.now(timezone.utc).strftime("%Y%m%d-%H%M%S-%f")).resolve()
    directory.mkdir(parents=True, exist_ok=False)
    manifest = dict(schema_version=1, format_version=2, status="running", started_utc=datetime.now(timezone.utc).isoformat(),
        executable=str(executable), executable_sha256=digest(executable), platform=platform.platform(),
        python=sys.version, source_run=str(source) if source else None, timing_version=2,
        image_selection_version=2, slow_image_count=args.slow_images, slow_images=[])
    try:
        manifest["dynamic_libraries"] = subprocess.run(["ldd", str(executable)], capture_output=True, text=True, check=False).stdout
        manifest["compiler"] = subprocess.run(["c++", "--version"], capture_output=True, text=True, check=False).stdout.splitlines()[0]
    except (OSError, IndexError):
        pass
    # Preserve original bytes; OpenCV detects the actual format rather than the extension.
    shutil.copyfile(map_path, directory / "map.png")
    manifest.update(original_map=str(map_path), map_sha256=digest(directory / "map.png"))
    mode = "demo" if args.rerun and not args.headless else "batch"
    command = [str(executable), "--mode", mode, "--map", str(directory / "map.png"), "--output", str(directory),
               "--slow-images", str(args.slow_images)]
    rerun_snapshot = None
    if inputs is not None:
        # Freeze exact generated inputs; seed remains stored and can be used for regeneration separately.
        rerun_snapshot = tempfile.TemporaryDirectory(prefix="tdt-rerun-")
        snapshot_path = Path(rerun_snapshot.name) / "inputs.json"
        write_json(snapshot_path, inputs)
        command += ["--inputs", str(snapshot_path), "--case-id", ",".join(str(c["id"]) for c in selected)]
        manifest["requested_case_ids"] = [c["id"] for c in selected]
        if manifest_source.get("executable_sha256") != manifest["executable_sha256"]:
            print("Note: executable differs from historical run; exact inputs are preserved, results may change.", flush=True)
    else:
        command += ["--suite", "random", "--count", str(args.count if args.count is not None else 1000)]
        for name in ("seed", "resolution", "max_iterations", "time_limit", "max_speed", "max_acc"):
            value = getattr(args, name)
            if value is not None:
                command += ["--" + name.replace("_", "-"), str(value)]
        if args.case_id:
            command += ["--case-id", str(args.case_id)]
            manifest["requested_case_ids"] = [args.case_id]
    manifest["command"] = command
    write_json(directory / "manifest.json", manifest)
    print(f"Results: {directory}", flush=True)
    process, code = None, 2
    try:
        process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace")
        for line in process.stdout:
            print(line, end="", flush=True)
        code = process.wait()
        manifest["returncode"] = code
        manifest["status"] = "complete" if code == 0 else "failed"
    except KeyboardInterrupt:
        manifest["status"] = "interrupted"
        code = 130
    except OSError as error:
        manifest["status"] = "failed"
        manifest["error"] = str(error)
    finally:
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        if process is not None and process.stdout is not None:
            process.stdout.close()
        completion = directory / "completion.json"
        completion_loaded = False
        if completion.exists():
            try:
                manifest["completion"] = read_json(completion)
                if not isinstance(manifest["completion"], dict) or any(type(manifest["completion"].get(field)) is not int
                       for field in ("completed", "stopped", "exception")):
                    raise ValueError("Invalid completion.json fields")
                if manifest["completion"]["stopped"]:
                    manifest["status"] = "stopped"
                if manifest["completion"].get("image_error"):
                    manifest["image_error"] = manifest["completion"]["image_error"]
                    code = 2
                completion_loaded = True
            except (ValueError, OSError, KeyError) as error:
                manifest["status"] = "incomplete"
                manifest["completion_error"] = str(error)
                code = 2
        if (directory / "inputs.json").exists():
            saved = read_json(directory / "inputs.json")
            manifest["inputs_sha256"] = digest(directory / "inputs.json")
            expected_ids = set(manifest.get("requested_case_ids", [case["id"] for case in saved["cases"]]))
            expected = len(expected_ids)
            manifest["expected_cases"] = expected
            completed_rows = read_rows(directory)
            completed_ids = {int(row["case_id"]) for row in completed_rows}
            if manifest["status"] == "complete" and (completed_ids != expected_ids or not completion_loaded
                    or manifest["completion"]["completed"] != len(completed_rows)):
                manifest["status"] = "incomplete"
                code = 2
        elif manifest["status"] == "complete":
            manifest["status"] = "incomplete"
            code = 2
        try:
            rows = summarize(directory, manifest, finalize_images=True)
            if manifest.get("report_error") or manifest.get("image_error"):
                code = 2
        except (ValueError, OSError, KeyError) as error:
            rows = read_rows(directory)
            manifest["status"] = "incomplete"
            manifest["report_error"] = str(error)
            code = 2
        finally:
            write_json(directory / "manifest.json", manifest)
            if completion_loaded:
                completion.unlink()
            if rerun_snapshot is not None:
                rerun_snapshot.cleanup()
    print(f"Report: {directory / 'summary.md'} ({len(rows)} completed, {manifest['status']})", flush=True)
    return code


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, OSError, KeyError, json.JSONDecodeError) as error:
        print(f"benchmark error: {error}", file=sys.stderr)
        sys.exit(2)
