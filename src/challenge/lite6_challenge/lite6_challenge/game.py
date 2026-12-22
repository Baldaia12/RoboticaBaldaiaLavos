"""Regras e escolha determinística de jogadas para um jogo do galo legal (FR-06)."""


CELLS = tuple(f'{file_}{rank}' for rank in '123' for file_ in 'abc')
WIN_LINES = (
    ('a1', 'b1', 'c1'), ('a2', 'b2', 'c2'), ('a3', 'b3', 'c3'),
    ('a1', 'a2', 'a3'), ('b1', 'b2', 'b3'), ('c1', 'c2', 'c3'),
    ('a1', 'b2', 'c3'), ('c1', 'b2', 'a3'),
)


class IllegalMove(ValueError):
    """Jogada recusada pelas regras; ``reason`` é um código curto legível por máquina."""

    def __init__(self, reason, message):
        super().__init__(message)
        self.reason = reason


class Game:
    def __init__(self):
        self.board = {cell: None for cell in CELLS}
        self.moves = []

    @classmethod
    def from_position(cls, x_cells=(), o_cells=()):
        """Um jogo numa posição dada (T-07 b: posições a uma jogada do fim).

        As jogadas são repetidas alternadamente, X primeiro, por isso a posição
        tem de ser alcançável: X tem tantas marcas como O ou mais uma, e ninguém
        ganhou antes da última marca.
        """
        x_cells, o_cells = list(x_cells), list(o_cells)
        if not 0 <= len(x_cells) - len(o_cells) <= 1:
            raise ValueError('X must have as many marks as O or one more')
        game = cls()
        for i in range(len(x_cells) + len(o_cells)):
            mark, source = ('X', x_cells) if i % 2 == 0 else ('O', o_cells)
            game.play(source[i // 2], mark)
        return game

    @property
    def to_move(self):
        """A marca que tem a vez (o X joga primeiro)."""
        x = sum(1 for value in self.board.values() if value == 'X')
        o = sum(1 for value in self.board.values() if value == 'O')
        return 'X' if x == o else 'O'

    def check(self, cell, mark):
        """Lança IllegalMove se ``mark`` não puder ser posta em ``cell`` agora."""
        cell = str(cell).strip().lower()
        mark = str(mark).strip().upper()
        if mark not in ('X', 'O'):
            raise IllegalMove('bad_mark', f'mark must be X or O, not {mark!r}')
        if cell not in self.board:
            raise IllegalMove('no_such_cell', f'cell {cell!r} does not exist (a1 .. c3)')
        if self.result() is not None:
            raise IllegalMove('game_over', f'the game has already ended ({self.result()})')
        if mark != self.to_move:
            raise IllegalMove('not_your_turn', f'it is {self.to_move} to play, not {mark}')
        if self.board[cell] is not None:
            raise IllegalMove('occupied', f'cell {cell} is occupied by {self.board[cell]}')
        return cell, mark

    def play(self, cell, mark):
        cell, mark = self.check(cell, mark)
        self.board[cell] = mark
        self.moves.append((mark, cell))

    def result(self):
        """'X' ou 'O' (vencedor), 'draw' (empate), ou None enquanto o jogo continua."""
        for line in WIN_LINES:
            marks = [self.board[cell] for cell in line]
            if marks[0] is not None and marks.count(marks[0]) == 3:
                return marks[0]
        if all(self.board[cell] is not None for cell in CELLS):
            return 'draw'
        return None

    def announce(self, robot_mark):
        """Desfecho do ponto de vista do robô: vitória, derrota ou empate."""
        result = self.result()
        if result is None:
            return None
        if result == 'draw':
            return 'draw'
        return 'robot_wins' if result == str(robot_mark).upper() else 'robot_loses'

    def legal_moves(self):
        if self.result() is not None:
            return []
        return [cell for cell in CELLS if self.board[cell] is None]

    def choose_robot_move(self, mark):
        """Escolhe uma jogada legal: ganhar, bloquear, centro, cantos e depois a primeira livre."""
        mark = mark.upper()
        other = 'O' if mark == 'X' else 'X'
        legal = self.legal_moves()
        for wanted in (mark, other):
            for cell in legal:
                self.board[cell] = wanted
                wins = self.result() == wanted
                self.board[cell] = None
                if wins:
                    return cell
        for cell in ('b2', 'a1', 'c1', 'a3', 'c3'):
            if cell in legal:
                return cell
        return legal[0] if legal else None

    def occupied(self):
        return [cell for cell in CELLS if self.board[cell] is not None]

    def text(self):
        """O tabuleiro visto pelo robô: linha 3 em cima, coluna a à esquerda."""
        rows = []
        for rank in '321':
            rows.append(f'{rank}  ' + ' | '.join(self.board[f'{file_}{rank}'] or ' '
                                                 for file_ in 'abc'))
        return ('\n   ---------\n'.join(rows)) + '\n   a   b   c'
