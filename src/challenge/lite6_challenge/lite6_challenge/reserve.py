"""Registo dos lugares das reservas (FR-05 a, c)."""


class EmptyReserve(RuntimeError):
    """Já não há marcas do tipo pedido: recusa sem movimento."""


class Reserve:
    """Que lugares das reservas ainda têm marca.

    ``occupied`` lista os lugares que têm marca no início (os lugares deixados
    vazios à mão ficam simplesmente de fora).  As marcas são tiradas por ordem
    fixa (o número mais baixo primeiro), cada lugar é usado uma vez, e um lugar
    que a garra encontre vazio é retirado para nunca mais ser tentado.
    """

    def __init__(self, names, occupied=None):
        self.names = [str(name).lower() for name in names]
        start = self.names if occupied is None else [str(n).lower() for n in occupied]
        unknown = sorted(set(start) - set(self.names))
        if unknown:
            raise ValueError(f'unknown supply places: {", ".join(unknown)}')
        self.full = {name: name in start for name in self.names}

    def available(self, mark):
        prefix = str(mark).lower()
        return [name for name in self.names if name[0] == prefix and self.full[name]]

    def next(self, mark):
        available = self.available(mark)
        if not available:
            raise EmptyReserve(f'the {str(mark).upper()} reserve is empty')
        return available[0]

    def take(self, name):
        name = str(name).lower()
        if not self.full.get(name, False):
            raise EmptyReserve(f'supply place {name} is empty')
        self.full[name] = False

    def mark_empty(self, name):
        self.full[str(name).lower()] = False

    def text(self):
        return ' '.join(f'{name}:{"#" if self.full[name] else "."}' for name in self.names)
