"""Message definitions: the ``@msg`` decorator and sized number types."""

from __future__ import annotations

import dataclasses
import types
import typing
from typing import Any, NewType, TypeVar

from kodora import _core

# Sized number types, for when ``int`` (64-bit) or ``float`` (64-bit) is not
# what you want. Use them as annotations: ``speed: kodora.f32``.
i8 = NewType("i8", int)
i16 = NewType("i16", int)
i32 = NewType("i32", int)
i64 = NewType("i64", int)
u8 = NewType("u8", int)
u16 = NewType("u16", int)
u32 = NewType("u32", int)
u64 = NewType("u64", int)
f32 = NewType("f32", float)
f64 = NewType("f64", float)

_SIZED = {
    i8: "i8",
    i16: "i16",
    i32: "i32",
    i64: "i64",
    u8: "u8",
    u16: "u16",
    u32: "u32",
    u64: "u64",
    f32: "f32",
    f64: "f64",
}
_BUILTIN = {bool: "bool", int: "int", float: "float", str: "str", bytes: "bytes"}

_SUPPORTED = (
    "bool, int, float, str, bytes, list[...], kodora.i8/i16/i32/i64/u8/u16/u32/u64/f32/f64 "
    "and other @msg classes"
)

T = TypeVar("T", bound=type)

SCHEMA_ATTRIBUTE = "__kodora_schema__"


def msg(cls: T) -> T:
    """Turns a class into a Kodora message.

    The class becomes a dataclass; its annotated fields define the message::

        @msg
        class Twist:
            linear: float
            angular: float
    """
    if not isinstance(cls, type):
        raise TypeError("@msg must be used on a class")
    if not dataclasses.is_dataclass(cls):
        cls = dataclasses.dataclass(cls)
    hints = typing.get_type_hints(cls)
    fields = []
    for field in dataclasses.fields(cls):
        spec = _spec(hints[field.name], cls.__name__, field.name)
        fields.append((field.name, spec))
    setattr(cls, SCHEMA_ATTRIBUTE, _core.Schema(cls.__name__, fields, cls))
    return cls


def schema_of(msg_type: Any) -> _core.Schema:
    """Returns the schema of a ``@msg`` class, with a clear error otherwise."""
    schema = getattr(msg_type, SCHEMA_ATTRIBUTE, None)
    if schema is None or not isinstance(msg_type, type):
        name = getattr(msg_type, "__name__", repr(msg_type))
        raise TypeError(
            f"`{name}` is not a Kodora message. Define it with the @kodora.msg decorator:\n\n"
            f"    @msg\n    class {name}:\n        ...\n"
        )
    return schema


def _spec(annotation: Any, message: str, field: str) -> Any:
    if annotation in _SIZED:
        return _SIZED[annotation]
    if annotation in _BUILTIN:
        return _BUILTIN[annotation]
    origin = typing.get_origin(annotation)
    if annotation is list or origin is list:
        (item,) = typing.get_args(annotation) or (None,)
        if item is None:
            raise TypeError(
                f"field `{field}` of `{message}`: say what the list contains, "
                "for example `list[float]`"
            )
        return ("list", _spec(item, message, field))
    if isinstance(annotation, type) and hasattr(annotation, SCHEMA_ATTRIBUTE):
        return getattr(annotation, SCHEMA_ATTRIBUTE)
    if isinstance(annotation, type) and dataclasses.is_dataclass(annotation):
        raise TypeError(
            f"field `{field}` of `{message}` uses `{annotation.__name__}`, which is a "
            f"dataclass but not a Kodora message: add @msg above `class {annotation.__name__}`"
        )
    name = getattr(annotation, "__name__", None) or repr(annotation)
    if isinstance(annotation, types.UnionType) or origin is typing.Union:
        name = repr(annotation)
    raise TypeError(
        f"field `{field}` of `{message}` has type `{name}`, which Kodora messages do not "
        f"support. Supported types: {_SUPPORTED}."
    )
