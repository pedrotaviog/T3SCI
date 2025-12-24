# Controle Digital de Sistemas Instáveis: Discretização via Tustin

Este repositório contém os scripts em Python desenvolvidos para o **Trabalho 3** da disciplina de **Sistemas de Controle I** (CEFET-MG). O projeto aborda o desafio de implementar um controlador digital para uma planta de segunda ordem instável e com ganho negativo (*Planta C - Trabalho 1*).

O foco principal é a transição do domínio contínuo ($s$) para o discreto ($z$) garantindo a preservação da estabilidade e desempenho.

## 🎯 Objetivos do Projeto

O trabalho divide-se em duas tarefas computacionais principais:

1.  **Otimização do Período de Amostragem ($T$):**
    * Algoritmo iterativo para determinar o maior $T$ possível que mantenha o erro de discretização (Tustin vs Contínuo) abaixo de 2,5%.
    * Comparação entre resposta contínua e discreta.

2.  **Projeto do Controlador Digital (Emulação):**
    * Discretização do controlador PID contínuo (validado no Trabalho 1) utilizando a Transformação Bilinear (Tustin).
    * Obtenção da Equação de Diferenças recursiva para implementação.
    * Validação da malha fechada digital (Estabilidade, Sobressinal e Tempo de Acomodação).

## ⚙️ Planta Analisada

A planta objeto de estudo (*Planta C*) possui a seguinte função de transferência:

$$G(s) = \frac{-8}{s^2 + 1,5s - 1}$$

*Características:* Sistema de segunda ordem, instável (polo no semiplano direito) e ganho estático negativo.

## 📋 Pré-requisitos

Para executar a simulação, é necessário ter instalado o **Python 3** e as seguintes bibliotecas de engenharia e plotagem:

* `numpy` (Cálculo numérico e vetorial)
* `matplotlib` (Geração de gráficos prontos para artigos/LaTeX)
* `control` (Python Control Systems Library)

### Instalação rápida

```bash
pip install numpy matplotlib control