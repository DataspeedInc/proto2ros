# Copyright (c) 2023 Robotics and AI Institute LLC dba RAI Institute. All rights reserved.

"""This module provides APIs to write ROS message and service specifications."""

import os
import pathlib
from typing import TYPE_CHECKING, List, Optional, Union

import inflection
from rosidl_adapter.parser import BaseType, Field, MessageSpecification, Type

if TYPE_CHECKING:
    from proto2ros.equivalences import ServiceEquivalence


def dump_as_comments(content: str) -> str:
    """Dumps the given content as ROS message comment."""
    return "\n".join("#" + line for line in content.splitlines())


def dump_message_specification(message_spec: MessageSpecification) -> str:
    """Dumps a ROS message specification back to a string."""
    output = []
    if "comment" in message_spec.annotations:
        comment = message_spec.annotations["comment"]
        output.append(dump_as_comments(comment))
    if message_spec.constants:
        output.append("")  # blank line
        for constant in message_spec.constants:
            if "comment" in constant.annotations:
                comment = constant.annotations["comment"]
                output.append(dump_as_comments(comment))
            output.append(str(constant))
    if message_spec.fields:
        output.append("")  # blank line
        for field in message_spec.fields:
            qualifiers: List[str] = []
            if "comment" in field.annotations:
                comment = field.annotations["comment"]
                output.append(dump_as_comments(comment))
            if field.annotations.get("deprecated"):
                qualifiers.append("deprecated")
            if field.annotations.get("type-erased"):
                qualifiers.append(f"is {field.type} (type-erased)")
                any_type = Type(str(field.type).replace(BaseType.__str__(field.type), "proto2ros/Any"))
                field = Field(any_type, field.name)
            line = str(field)
            if qualifiers:
                line += "  # " + ", ".join(qualifiers)
            output.append(line)
    return "\n".join(output)


def which_message_specification(
    message_spec: MessageSpecification,
    root: Optional[Union[str, os.PathLike[str]]] = None,
) -> pathlib.Path:
    """Returns an .msg file path for a given ROS message specification.

    ROS .msg file name conversions are observed in the process.

    Args:
        message_spec: source ROS message specification.
        root: optional root directory for .msg file.

    Returns:
        the full .msg file path.
    """
    if root is None:
        root = "."
    return pathlib.Path(root) / f"{message_spec.msg_name}.msg"


def dump_service_specification(service_eq: "ServiceEquivalence") -> str:
    """Dumps a ROS service specification to a string.

    The output format is the standard ROS ``.srv`` format: a single field
    referencing the request ``.msg`` type, a ``---`` separator line, and a
    single field referencing the response ``.msg`` type.

    Either side is left empty (void) when the corresponding Protobuf type is
    ``google.protobuf.Empty`` (i.e. when the equivalence is ``None``).

    Using message references rather than inlining fields keeps the ``.srv``
    clean and consistent with the generated ``.msg`` files, which already
    handle ``has_field`` / ``*_FIELD_SET`` presence tracking correctly.

    Args:
        service_eq: the service equivalence relation to dump.

    Returns:
        the ``.srv`` file content as a string.
    """
    def _side(eq: "Optional[Equivalence]") -> str:  # type: ignore[name-defined]
        if eq is None:
            return ""
        spec = eq.message_spec
        field_name = inflection.underscore(spec.msg_name)
        return f"{spec.base_type} {field_name}"

    return _side(service_eq.request_equivalence) + "\n---\n" + _side(service_eq.response_equivalence)


def which_service_specification(
    service_eq: "ServiceEquivalence",
    root: Optional[Union[str, os.PathLike[str]]] = None,
) -> pathlib.Path:
    """Returns a .srv file path for a given service equivalence.

    Args:
        service_eq: the service equivalence relation.
        root: optional root directory for the .srv file.

    Returns:
        the full .srv file path.
    """
    if root is None:
        root = "."
    return pathlib.Path(root) / f"{service_eq.srv_name}.srv"
