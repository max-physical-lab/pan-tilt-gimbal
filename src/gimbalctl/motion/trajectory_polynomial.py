"""Small pure helpers for polynomial trajectory boundary conditions."""

from __future__ import annotations


def polynomial_from_boundary(
    start: tuple[float, ...], end: tuple[float, ...], duration: float
) -> tuple[float, ...]:
    """Solve normalized polynomial coefficients for endpoint derivatives."""

    if len(start) != len(end) or len(start) not in (3, 4):
        raise ValueError("trajectory boundary must contain 3 or 4 derivatives")
    boundary_order = len(start)
    degree = boundary_order * 2 - 1
    coefficients = [0.0] * (degree + 1)
    for derivative, value in enumerate(start):
        coefficients[derivative] = value * duration**derivative / _factorial(derivative)

    matrix: list[list[float]] = []
    rhs: list[float] = []
    for derivative, end_value in enumerate(end):
        row = [
            _falling_factorial(power, derivative)
            for power in range(boundary_order, degree + 1)
        ]
        known = sum(
            coefficients[power] * _falling_factorial(power, derivative)
            for power in range(derivative, boundary_order)
        )
        matrix.append(row)
        rhs.append(end_value * duration**derivative - known)

    coefficients[boundary_order:] = _solve_linear_system(matrix, rhs)
    return tuple(coefficients)


def polynomial_derivative(coefficients: tuple[float, ...], t: float, order: int) -> float:
    """Evaluate one derivative of a normalized polynomial."""

    if order < 0:
        raise ValueError("derivative order cannot be negative")
    if order >= len(coefficients):
        return 0.0
    return sum(
        coefficient * _falling_factorial(power, order) * t ** (power - order)
        for power, coefficient in enumerate(coefficients)
        if power >= order
    )


def _solve_linear_system(matrix: list[list[float]], rhs: list[float]) -> list[float]:
    size = len(rhs)
    augmented = [row[:] + [value] for row, value in zip(matrix, rhs)]
    for column in range(size):
        pivot = max(range(column, size), key=lambda row: abs(augmented[row][column]))
        if abs(augmented[pivot][column]) < 1e-14:
            raise ValueError("trajectory boundary matrix is singular")
        augmented[column], augmented[pivot] = augmented[pivot], augmented[column]
        scale = augmented[column][column]
        augmented[column] = [value / scale for value in augmented[column]]
        for row in range(size):
            if row == column:
                continue
            factor = augmented[row][column]
            augmented[row] = [
                value - factor * pivot_value
                for value, pivot_value in zip(augmented[row], augmented[column])
            ]
    return [augmented[index][-1] for index in range(size)]


def _falling_factorial(value: int, order: int) -> int:
    result = 1
    for item in range(value - order + 1, value + 1):
        result *= item
    return result


def _factorial(value: int) -> int:
    result = 1
    for item in range(2, value + 1):
        result *= item
    return result
