# Configuração

`challenge.yaml` contém todos os valores ajustáveis do sistema. Em particular,
as velocidades de trânsito e contacto não estão escondidas no código.

O alvo `sim` já contém os três pontos conhecidos do tabuleiro fornecido. Antes
de usar o robô real é obrigatório medir os `reference_points` de `real` (pontas
exteriores das linhas da grelha, com `ros2 run lite6_challenge touch`), mudar
`calibrated` para `true` e, para o T-01, preencher `check_points` com os quatro
cruzamentos interiores tocados (`ros2 run lite6_challenge check_board`).

Todas as alturas (`grasp_height`, `flight_height`, `wait_height`) são do
`link_tcp` acima da bancada; `tool.tcp_offset` converte-as para o `link_eef`.
