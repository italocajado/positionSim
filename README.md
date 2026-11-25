# PositionSim – Simulador PID de Posição de Azimute de Antena

Simulador web do trabalho em equipe de **Sistemas de Controle (Controlador PID)**. A planta é o sistema de controle de posição de azimute de antena de Nise, *Engenharia de Sistemas de Controle*, 6ª ed. (Configuração 1).

A página já abre com os valores padrão do livro e do relatório. Todos os parâmetros podem ser alterados, e os resultados são recalculados na hora.

## O que o simulador mostra

| Seção | Conteúdo | Itens do trabalho |
|---|---|---|
| 1. Planta e malha aberta | P(s) = θo/U, G(s) = Kpot·P(s), polos e resposta em malha aberta para U = 1 V | 2 e 3 |
| 2. Critério de Routh | Arranjo de Routh com ganho K, faixa de estabilidade, Kcr, ωcr e Pcr | 4 |
| 3. Sintonia | Ziegler-Nichols (2º método, por Routh) e ensaio do relé com regras de Tyreus-Luyben | 6 e 8 |
| 4. Malha fechada | Saída θo(t), sinal de controle u(t), sobressinal, tempos, polos, ζ, ωn, ωd e tipo de amortecimento | 5, 7, 9, 10 e 11 |

## Parâmetros que podem ser alterados

- **Planta:** Kpot, Kg, K1, a, Km e am.
- **Controlador:** PID (Kp, Ki, Kd e o filtro derivativo N) ou somente proporcional (K). Os botões preenchem os ganhos de Ziegler-Nichols ou do relé + Tyreus-Luyben calculados para a planta atual.
- **Simulação:** amplitude do degrau, tempos finais, amplitude do relé e limite opcional de u(t) (saturação com anti-windup).

Valores padrão: Kpot = 0,318; Kg = 0,1; K1 = 100; a = 100; Km = 2,083; am = 1,71. O PID padrão é o controlador escolhido no relatório: Kp = 1075, Ki = 955,9 s⁻¹ e Kd = 87,2 s.

## Como usar

Abra pelo GitHub Pages (veja abaixo) ou rode localmente. Como a página usa módulos JavaScript, ela precisa de um servidor local; abrir o `index.html` direto do disco não funciona em todos os navegadores.

```bash
python3 -m http.server 8000
# depois abra http://localhost:8000
```

### Publicar no GitHub Pages

Em **Settings → Pages**, escolha **Deploy from a branch**, a branch `main` e a pasta `/ (root)`. O link fica no formato `https://italocajado.github.io/positionSim/`.

## Modelo

- O modelo é linear e é simulado por Runge-Kutta de 4ª ordem com passo de 0,1 ms. Os estados são a saída do amplificador, a velocidade e o ângulo do motor, a integral do erro e o erro filtrado.
- O PID age sobre o erro em tensão, Kpot·(θi − θo), na forma paralela Kp + Ki/s + Kd·s/(Tf·s + 1), com Tf = Td/N.
- Os polos em malha fechada são calculados com o PID ideal, pela equação s⁴ + (a + am)s³ + (a·am + kG·Kd)s² + kG·Kp·s + kG·Ki = 0, com kG = Kpot·K1·Km·Kg.
- No ensaio do relé, o ganho último vem da função descritiva, Ku = 4d/(πa).

Com os parâmetros exatos, o ganho do ramo direto é 6,624. Nise arredonda para 6,63, por isso o livro obtém Kcr = 2623 e o simulador mostra 2626.

## Validação

`tests/validate.mjs` confere o motor de cálculo contra os valores do relatório (simulação em Python/SciPy): Kcr, Pcr, Ku, Pu, sobressinal, tempo de acomodação, pico de u(t), polos dominantes e ζ.

```bash
node tests/validate.mjs
```

## Estrutura

```
index.html        interface
css/style.css     estilos
js/model.js       motor de cálculo (planta, Routh, sintonias, simulação, raízes)
js/app.js         interface, gráficos SVG e tabelas
tests/validate.mjs validação numérica
```

## Referências

- N. S. Nise, *Engenharia de Sistemas de Controle*, 6. ed. Rio de Janeiro: LTC.
- K. Ogata, *Engenharia de Controle Moderno*, 5. ed. São Paulo: Pearson.
- K. J. Åström e T. Hägglund, "Automatic tuning of simple regulators with specifications on phase and amplitude margins", *Automatica*, 1984.
- W. L. Luyben e M. L. Luyben, *Essentials of Process Control*. McGraw-Hill, 1997.
