Seguidor de linha - VCIOT 2026 - Grupo 19

Equipe: Arthur Sebastian Guarniz de Castro, Filipe Ribeiro Simões, William Kenzo Nakao.

Escolhemos controlar o carro pelo próprio controller do Webots, sem controle externo. Assim basta abrir o mundo e apertar play, sem precisar abrir outro programa ou configurar nada a mais em cada computador. O controller também roda junto com a simulação, então cada imagem da câmera já vira um comando para as rodas, sem atraso de comunicação. O processamento é leve (a imagem da câmera tem 126 x 128 pixels), então não precisava rodar fora.

O carro usa a câmera e o OpenCV para achar a linha preta e um controle PD para corrigir a direção. Ele para quando chega na faixa vermelha do fim da pista.

Para rodar: Webots R2025a e Python 3 com opencv-python e numpy (pip install opencv-python numpy). Depois é só abrir worlds/carro.wbt e apertar play.
