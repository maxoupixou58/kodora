import dataclasses

import pytest

import kodora
from kodora import MessageError, msg


@msg
class Point:
    x: float
    y: float


@msg
class Everything:
    flag: bool
    count: int
    ratio: float
    name: str
    raw: bytes
    small: kodora.i8
    unsigned: kodora.u16
    single: kodora.f32
    values: list[float]
    origin: Point
    path: list[Point]


def everything() -> Everything:
    return Everything(
        flag=True,
        count=-42,
        ratio=0.5,
        name="robot 🤖",
        raw=b"\x00\xff",
        small=-8,
        unsigned=65535,
        single=1.5,
        values=[1.0, 2.0],
        origin=Point(0.0, 0.0),
        path=[Point(1.0, 2.0), Point(3.0, 4.0)],
    )


def test_msg_makes_a_dataclass() -> None:
    assert dataclasses.is_dataclass(Point)
    assert Point(1.0, 2.0) == Point(x=1.0, y=2.0)


def test_signature_uses_python_names() -> None:
    schema = Point.__kodora_schema__
    assert schema.signature == "Point(x: float, y: float)"


def test_roundtrip_all_types() -> None:
    schema = Everything.__kodora_schema__
    message = everything()
    assert schema.decode(schema.encode(message)) == message


def test_ints_are_accepted_for_floats() -> None:
    schema = Point.__kodora_schema__
    assert schema.decode(schema.encode(Point(1, 2))) == Point(1.0, 2.0)


def test_wrong_field_type_names_the_field() -> None:
    schema = Point.__kodora_schema__
    with pytest.raises(MessageError) as info:
        schema.encode(Point(x="left", y=0.0))
    assert info.value.code == "KD0201"
    assert "field `x` of `Point`: expected float, got str" in str(info.value)


def test_out_of_range_int_is_reported() -> None:
    schema = Everything.__kodora_schema__
    message = dataclasses.replace(everything(), small=300)
    with pytest.raises(MessageError, match="300 does not fit in i8"):
        schema.encode(message)


def test_nested_path_in_errors() -> None:
    schema = Everything.__kodora_schema__
    message = dataclasses.replace(everything(), path=[Point(1.0, 2.0), Point(3.0, None)])
    with pytest.raises(MessageError, match=r"field `path\[1\]\.y`"):
        schema.encode(message)


def test_unsupported_annotation_is_explained() -> None:
    with pytest.raises(TypeError, match="has type `dict`.*Supported types"):

        @msg
        class Bad:
            data: dict


def test_list_without_item_type_is_explained() -> None:
    with pytest.raises(TypeError, match=r"list\[float\]"):

        @msg
        class Bad:
            data: list


def test_plain_dataclass_field_is_explained() -> None:
    @dataclasses.dataclass
    class Plain:
        x: float

    with pytest.raises(TypeError, match="add @msg above `class Plain`"):

        @msg
        class Bad:
            inner: Plain
