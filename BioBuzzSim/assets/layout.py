"""Generate optional import files from an existing macOS layout. Never write to AdvantageScope."""
from pathlib import Path
import json
import plistlib

home = Path.home() / "Library/Application Support/AdvantageScope"
with open("/Applications/AdvantageScope.app/Contents/Info.plist", "rb") as f:
    version = plistlib.load(f)["CFBundleShortVersionString"]
state = json.loads((home / ("state-" + version.replace(".", "_") + ".json")).read_text())
state["version"] = version
out = Path(__file__).resolve().parents[1] / "AdvantageScope"
out.mkdir(exist_ok=True)
original = out / "Original.json"
if not original.exists():
    original.write_text(json.dumps(state, indent=2) + "\n")

for hub in state["hubs"]:
    for tab in hub["state"]["tabs"]["tabs"]:
        field = tab.get("controller") or {}
        if field.get("game") != "FTC:2026-2027 Field":
            continue
        sources = field["sources"]
        for i, robot in enumerate(sources):
            if robot["type"] != "robot" or robot["logKey"] != "RealOutputs/Mecanum/position ftc coords (m)":
                continue
            robot["options"]["model"] = "SFR BioBuzz Sim"
            additions = []
            for name, variant in (("Components", None), ("Pollen", "Pollen"),
                                  ("BlueNectar", "Nectar (Blue)"), ("RedNectar", "Nectar (Red)")):
                key = "RealOutputs/BioBuzz/3D/" + name
                if any(s["logKey"] == key for s in sources):
                    continue
                additions.append(dict(type="gamePiece" if variant else "component",
                                      logKey=key, logType="Pose3d[]", visible=True,
                                      options={"variant":variant} if variant else {}))
            for source in additions:
                if source["type"] == "component":
                    sources.insert(i+1, source)
                else:
                    sources.append(source)
            (out / "BioBuzz.json").write_text(json.dumps(state, indent=2) + "\n")
            print("Saved optional import files in", out)
            raise SystemExit(0)
raise SystemExit("No BioBuzz Mecanum robot found. Bind the four sources manually as in README.md.")
