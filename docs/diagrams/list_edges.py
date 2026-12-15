"""Print every publisher, subscription, client, service and action the nodes create, to check docs/nodes.md."""

import ast
import re
import sys
from pathlib import Path

CALLS = {"create_subscription", "create_publisher", "create_client", "create_service", "ActionServer", "ActionClient"}
root = Path(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).resolve().parents[2])
for path in sorted(root.glob("krazy8_*/krazy8_*/*.py")):
    source = path.read_text()
    found = []
    for node in ast.walk(ast.parse(source)):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        name = func.attr if isinstance(func, ast.Attribute) else getattr(func, "id", "")
        if name in CALLS:
            args = [re.sub(r"\s+", " ", ast.get_source_segment(source, a) or "") for a in node.args[:3]]
            found.append(f"  {name}: {' | '.join(args)}")
    if found:
        print(path.relative_to(root))
        print("\n".join(found))
