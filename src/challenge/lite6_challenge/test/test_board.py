import numpy as np
import pytest

from lite6_challenge.board import (GRID_CROSSINGS, BoardFrame, BoardLayout,
                                   registration_errors)


def layout():
    frame = BoardFrame.from_three_points(
        [0.24, 0.0, -0.006], [0.30, 0.0, -0.006], [0.24, 0.06, -0.006])
    return BoardLayout(frame)


def test_three_point_frame_is_rigid_and_right_handed():
    frame = layout().frame.T_base_board
    R = frame[:3, :3]
    np.testing.assert_allclose(R.T @ R, np.eye(3), atol=1e-12)
    assert np.linalg.det(R) == pytest.approx(1.0)
    np.testing.assert_allclose(frame[:3, 3], [0.24, 0.0, -0.006])


def test_cell_coordinates_follow_handout_convention():
    board = layout()
    np.testing.assert_allclose(board.cell_xy('b2'), [0.0, 0.0])
    np.testing.assert_allclose(board.cell_xy('a1'), [-0.06, 0.06])
    np.testing.assert_allclose(board.cell_xy('c3'), [0.06, -0.06])


def test_supply_coordinates_and_validation():
    board = layout()
    np.testing.assert_allclose(board.supply_xy('x1'), [-0.09, 0.14])
    np.testing.assert_allclose(board.supply_xy('x5'), [0.09, 0.14])
    np.testing.assert_allclose(board.supply_xy('o1'), [-0.0675, -0.14])
    with pytest.raises(ValueError):
        board.supply_xy('o5')


def test_least_squares_fit_recovers_the_frame_and_t01_errors():
    true = layout().frame
    board_points = [[-0.09, 0.03, 0.004], [0.09, 0.03, 0.004], [-0.09, -0.03, 0.004],
                    [0.09, -0.03, 0.004]]
    measured = [true.point(p) for p in board_points]
    fitted = BoardFrame.from_correspondences(board_points, measured)
    np.testing.assert_allclose(fitted.T_base_board, true.T_base_board, atol=1e-9)
    checks = {name: true.point([x, y, 0.004]) + [0.001, 0.0, 0.0]
              for name, (x, y) in GRID_CROSSINGS.items()}
    errors = registration_errors(fitted, checks)
    assert all(abs(e[4] - 0.001) < 1e-9 for e in errors)


def test_collinear_reference_points_are_refused():
    with pytest.raises(ValueError):
        BoardFrame.from_correspondences([[0, 0, 0], [1, 0, 0], [2, 0, 0]],
                                        [[0, 0, 0], [1, 0, 0], [2, 0, 0]])
