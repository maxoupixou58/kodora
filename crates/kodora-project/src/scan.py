"""What the code of Kodora nodes says about them, read without running it.

Kodora runs this script with `python -I -c` and the files to read as
arguments. It prints one line of JSON: a list with, for each file, the
topics it publishes and listens to, its parameters and its services, or the
error that prevented reading it. Only the standard library is used.

A name or a type the code computes (an f-string, a variable) is "?".
"""

import ast
import json
import sys

UNKNOWN = "?"


def text(node: ast.expr | None) -> str:
    """A name written as a string in the code, or "?"."""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    return UNKNOWN


def type_name(node: ast.expr | None) -> str:
    """A message type: `Twist`, `msgs.Twist` or `"Twist"`; otherwise "?"."""
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute):
        return node.attr
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value.rsplit(".", 1)[-1]
    return UNKNOWN


def argument(call: ast.Call, position: int, keyword: str) -> ast.expr | None:
    """The argument of `call` at `position`, or named `keyword`."""
    if len(call.args) > position:
        return call.args[position]
    for item in call.keywords:
        if item.arg == keyword:
            return item.value
    return None


def value(node: ast.expr | None) -> object:
    """A literal value (number, text, list...), or None."""
    if node is None:
        return None
    try:
        return ast.literal_eval(node)
    except (ValueError, TypeError, SyntaxError, MemoryError, RecursionError):
        return None


def first_parameter_type(function: ast.FunctionDef | ast.AsyncFunctionDef) -> str:
    arguments = function.args.posonlyargs + function.args.args
    if arguments and arguments[0].annotation is not None:
        return type_name(arguments[0].annotation)
    return UNKNOWN


def node_names(tree: ast.Module, kinds: tuple[str, ...] = ("Node", "Robot")) -> set[str]:
    """The variables that hold a node: `node = Node("avoid")`, `robot = Robot()`."""
    names = set()
    for item in ast.walk(tree):
        if (
            isinstance(item, ast.Assign)
            and isinstance(item.value, ast.Call)
            and type_name(item.value.func) in kinds
        ):
            for target in item.targets:
                if isinstance(target, ast.Name):
                    names.add(target.id)
    return names


def robot_uses(tree: ast.Module) -> list | None:
    """What the code does with the parts of a robot: `robot.lidar.closest()`
    gives ["lidar", "closest"]. None without `robot = Robot()`."""
    robots = node_names(tree, ("Robot",))
    if not robots:
        return None
    found = [
        item
        for item in ast.walk(tree)
        if isinstance(item, ast.Attribute)
        and isinstance(item.value, ast.Attribute)
        and isinstance(item.value.value, ast.Name)
        and item.value.value.id in robots
    ]
    # In the order of the code (`ast.walk` goes level by level).
    found.sort(key=lambda item: (item.lineno, item.col_offset))
    uses = []
    for item in found:
        use = [item.value.attr, item.attr]
        if use not in uses:
            uses.append(use)
    return uses


def scan(source: str, filename: str) -> dict:
    tree = ast.parse(source, filename)
    nodes = node_names(tree)
    found: dict = {"publishers": [], "subscribers": [], "params": [], "services": []}
    uses = robot_uses(tree)
    if uses is not None:
        found["robot"] = uses

    def method(call: ast.AST) -> str | None:
        """`publisher` for `node.publisher(...)` on a node of this file."""
        if not (isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)):
            return None
        owner = call.func.value
        # Without `x = Node(...)` (a node made elsewhere), any owner will do.
        if nodes and not (isinstance(owner, ast.Name) and owner.id in nodes):
            return None
        return call.func.attr

    for item in ast.walk(tree):
        name = method(item)
        if name == "publisher":
            topic = text(argument(item, 0, "topic"))
            found["publishers"].append([topic, type_name(argument(item, 1, "msg_type"))])
        elif name == "subscriber":
            topic = text(argument(item, 0, "topic"))
            found["subscribers"].append([topic, type_name(argument(item, 1, "msg_type"))])
        elif name == "param":
            found["params"].append(
                [text(argument(item, 0, "name")), value(argument(item, 1, "default"))]
            )
        if isinstance(item, ast.FunctionDef | ast.AsyncFunctionDef):
            for decorator in item.decorator_list:
                kind = method(decorator)
                if kind == "subscribe":
                    topic = text(argument(decorator, 0, "topic"))
                    given = argument(decorator, 1, "msg_type")
                    message = type_name(given) if given is not None else UNKNOWN
                    if message == UNKNOWN:
                        message = first_parameter_type(item)
                    found["subscribers"].append([topic, message])
                elif kind == "service":
                    request = first_parameter_type(item)
                    response = type_name(item.returns) if item.returns else UNKNOWN
                    service = text(argument(decorator, 0, "name"))
                    found["services"].append([service, request, response])
    return found


def read(path: str) -> dict:
    try:
        with open(path, encoding="utf-8-sig") as file:
            source = file.read()
    except (OSError, UnicodeDecodeError) as err:
        return {"error": f"cannot read the file: {err}"}
    try:
        return scan(source, path)
    except SyntaxError as err:
        return {"error": f"line {err.lineno}: {err.msg}"}
    except (ValueError, RecursionError, MemoryError) as err:
        return {"error": str(err)}


print(json.dumps([read(path) for path in sys.argv[1:]]))
