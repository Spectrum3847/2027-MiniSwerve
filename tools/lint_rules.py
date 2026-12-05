"""Repo rules that a machine can check. Run: python tools/lint_rules.py (check.sh and CI run it)."""

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# Classes that run off the main loop. AdvantageKit's Logger is main-thread only.
OFF_MAIN_THREAD = [
    "src/main/java/frc/spectrumLib/swerve/SwerveThread.java",
    "src/main/java/frc/spectrumLib/swerve/SwerveIOPhoenix.java",
    "src/main/java/frc/spectrumLib/swerve/PacedSignals.java",
    "src/main/java/frc/spectrumLib/swerve/SampleGuard.java",
    "src/main/java/frc/spectrumLib/swerve/SampleQueue.java",
    "src/main/java/frc/spectrumLib/battery/BatteryTagIOSerial.java",
    "src/main/java/frc/spectrumLib/battery/SerialTransport.java",
    "src/main/java/frc/spectrumLib/battery/Pn532.java",
    "src/main/java/frc/spectrumLib/robotsettings/SettingStore.java",
]

# Branch protection on main requires these CI job names; renaming one blocks every PR.
REQUIRED_CI_JOBS = ["build", "tuning-mode", "no-ctre-swerve"]

HISTORY = re.compile(
    r"\b(used to be|we used to|it used to|was changed to|before this change)\b", re.I
)
COMMENT_LINE = re.compile(r"^\s*(//|\*|/\*\*)")
MD_LINK = re.compile(r"\]\(([^)#\s]+)(#[^)]*)?\)")


def tracked(*patterns):
    out = subprocess.run(
        ["git", "ls-files", "-z", "--", *patterns], cwd=ROOT, capture_output=True, check=True
    ).stdout.decode()
    return [ROOT / p for p in out.split("\0") if p and (ROOT / p).is_file()]


def lines(path):
    try:
        return path.read_text(encoding="utf-8").splitlines()
    except UnicodeDecodeError:
        print(f"{path.relative_to(ROOT)}: not UTF-8 (run tools/fix-text.sh)")
        sys.exit(1)


def main():
    errors = []

    def fail(path, n, msg):
        errors.append(f"{path.relative_to(ROOT)}:{n}: {msg}")

    java = tracked("*.java")
    main_java = [p for p in java if "/src/test/" not in p.as_posix()]

    for p in java:
        for n, line in enumerate(lines(p), 1):
            if "com.ctre.phoenix6.swerve" in line:
                fail(p, n, "CTRE's swerve API is not used here; our swerve is our own")
            if COMMENT_LINE.match(line) and HISTORY.search(line):
                fail(p, n, "comment narrates history; describe what the code does now")

    for p in tracked("src/main/java/frc/spectrumLib/*.java"):
        for n, line in enumerate(lines(p), 1):
            if re.match(r"\s*import\s+(static\s+)?frc\.robot\.", line):
                fail(p, n, "spectrumLib must not import frc.robot; it moves to its own repo")

    for p in java:
        if p.name == "RobotContainer.java":
            fail(p, 1, "no RobotContainer; Robot owns subsystems as fields")

    run_mode = ROOT / "src/main/java/frc/robot/RunMode.java"
    if not run_mode.exists() or not re.search(
        r"^ *public static final boolean TUNING_MODE = false;", "\n".join(lines(run_mode)), re.M
    ):
        fail(run_mode, 1, "TUNING_MODE must be false on main")

    for rel in OFF_MAIN_THREAD:
        p = ROOT / rel
        if not p.exists():
            fail(p, 1, "listed in OFF_MAIN_THREAD but missing; update tools/lint_rules.py")
            continue
        for n, line in enumerate(lines(p), 1):
            if re.search(r"\bLogger\.", line) and not COMMENT_LINE.match(line):
                fail(p, n, "Logger is main-thread only; queue the data for the main loop")

    ci = ROOT / ".github/workflows/main.yml"
    jobs = re.findall(r"^  ([\w-]+):\s*$", "\n".join(lines(ci)), re.M)
    for job in REQUIRED_CI_JOBS:
        if job not in jobs:
            fail(ci, 1, f"CI job '{job}' is required by branch protection; keep its name")

    for p in main_java:
        text = lines(p)
        if len(text) > 400 and not any("Over 400 lines" in l for l in text[:80]):
            fail(p, 1, "over 400 lines: say in the header ('Over 400 lines ...') why it is one job")

    for p in tracked("*.md"):
        for n, line in enumerate(lines(p), 1):
            for m in MD_LINK.finditer(line):
                target = m.group(1)
                if re.match(r"[a-z]+:", target):
                    continue
                if not (p.parent / target).exists():
                    fail(p, n, f"broken link: {target}")

    for p in tracked("*.md", "*.java", "*.py", "*.sh", "*.gradle", "*.yml"):
        for n, line in enumerate(lines(p), 1):
            if "\u2014" in line or "\u2013" in line:
                fail(p, n, "em or en dash; use a period or a comma")

    for e in errors:
        print(e)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
