import pytest

from lite6_challenge.game import Game, IllegalMove
from lite6_challenge.reserve import EmptyReserve, Reserve


def test_legal_moves_and_winner():
    game = Game()
    for cell, mark in (('a1', 'X'), ('a2', 'O'), ('b1', 'X'), ('b2', 'O'), ('c1', 'X')):
        game.play(cell, mark)
    assert game.result() == 'X'
    assert game.announce('X') == 'robot_wins' and game.announce('O') == 'robot_loses'
    with pytest.raises(IllegalMove) as error:
        game.play('c3', 'O')
    assert error.value.reason == 'game_over'


@pytest.mark.parametrize('cell,mark,reason', [
    ('b2', 'O', 'occupied'), ('d4', 'O', 'no_such_cell'), ('a1', 'X', 'not_your_turn')])
def test_illegal_moves_are_refused_with_reason(cell, mark, reason):
    game = Game()
    game.play('b2', 'X')
    with pytest.raises(IllegalMove) as error:
        game.play(cell, mark)
    assert error.value.reason == reason
    assert game.moves == [('X', 'b2')]


def test_robot_wins_or_blocks_before_other_preferences():
    game = Game.from_position(['a1', 'b1'], ['a2', 'b2'])
    assert game.choose_robot_move('X') == 'c1'
    game = Game.from_position(['a1', 'c3'], ['a2', 'b2'])
    assert game.choose_robot_move('X') == 'c2'


def test_draw_and_one_move_from_the_end():
    game = Game.from_position(['a3', 'c3', 'a2', 'b1'], ['b3', 'b2', 'c2', 'a1'])
    game.play('c1', 'X')
    assert game.result() == 'draw' and game.announce('X') == 'draw'
    assert game.legal_moves() == []


def test_reserve_skips_empty_places_and_reports_empty():
    reserve = Reserve(['x1', 'x2', 'x3', 'o1'], occupied=['x2', 'x3', 'o1'])
    assert reserve.next('X') == 'x2'
    reserve.take('x2')
    reserve.mark_empty('x3')
    with pytest.raises(EmptyReserve):
        reserve.next('X')
    with pytest.raises(EmptyReserve):
        reserve.take('x1')
    assert reserve.next('O') == 'o1'
