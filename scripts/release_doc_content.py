"""Check profile examples and publish the installed wheel's profile schema."""

import json
import re
from importlib.metadata import version
from pathlib import Path
from tempfile import TemporaryDirectory

from ringfour.version import PROTOCOL_VERSION
from ringfour_agent.models.profile import KNOWN_CAPABILITIES, RobotProfile
from ringfour_agent.profile import load_profile

COMPONENT = "agent"


def schema_type(field: dict) -> str:
    if "$ref" in field:
        return field["$ref"].split("/")[-1]
    if "anyOf" in field:
        return " or ".join(schema_type(value) for value in field["anyOf"])
    if "enum" in field:
        return " or ".join(str(value) for value in field["enum"])
    return field.get("type", "any")


def field_rows(definition: dict) -> list[str]:
    rows = ["| Field | Type | Required | Default |", "|---|---|---|---|"]
    for field, info in definition["properties"].items():
        required = "Yes" if field in definition.get("required", ()) else "No"
        default = f"`{json.dumps(info['default'], ensure_ascii=False)}`" if "default" in info else "—"
        rows.append(f"| `{field}` | `{schema_type(info)}` | {required} | {default} |")
    return rows


def validate_and_generate(files: dict[str, bytes]) -> dict[str, bytes]:
    count = 0
    with TemporaryDirectory() as temporary:
        profile = Path(temporary) / "profile.yaml"
        for name, body in files.items():
            if not name.endswith(".md"):
                continue
            text = body.decode()
            for snippet in re.findall(r"^\x60{3}yaml profile\n(.*?)^\x60{3}$", text, re.M | re.S):
                profile.write_text(snippet)
                load_profile(profile)
                count += 1
            for snippet in re.findall(r"^\x60{3}python\n(.*?)^\x60{3}$", text, re.M | re.S):
                compile(snippet, name, "exec")
    if not count:
        raise ValueError("No complete profile examples were validated")

    schema = RobotProfile.model_json_schema()
    rendered = [
        "---", "title: Robot profile reference",
        "description: Profile fields and the machine-readable schema for the released Ringfour Agent.",
        "---", "",
        f"Agent {version('ringfour-agent')}, protocol {PROTOCOL_VERSION}.",
        "",
        "Download the [robot profile JSON Schema](./assets/robot-profile.schema.json) for editor and tooling support.",
        "The Agent's parser also applies runtime model validators. Use [Validate a robot profile](./validate-a-profile.md) for those checks.",
        "",
        "## Top-level fields", "",
        *field_rows(schema),
    ]
    rendered.extend(["", "## Advertised capability sections", "",
                     ", ".join(f"`{name}`" for name in KNOWN_CAPABILITIES) + ".", "",
                     "## Section fields", ""])
    for name, definition in sorted(schema["$defs"].items()):
        if "properties" not in definition:
            continue
        rendered.extend([f"### `{name}`", "", *field_rows(definition), ""])
    print(f"Validated {count} complete YAML profiles with the installed Agent parser")
    return {
        "profile-reference.md": "\n".join(rendered).encode(),
        "assets/robot-profile.schema.json": (json.dumps(schema, indent=2) + "\n").encode(),
    }
