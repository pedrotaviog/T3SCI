import numpy as np
import matplotlib.pyplot as plt
import control as ct

plt.rcParams.update({
    'font.size': 18,         
    'axes.titlesize': 24,      
    'axes.labelsize': 20,     
    'xtick.labelsize': 20,     
    'ytick.labelsize': 20,     
    'legend.fontsize': 20,     
    'lines.linewidth': 3.0,    
    'grid.linewidth': 1.0,   
    'figure.titlesize': 22    
})

# DEFINIÇÃO DO SISTEMA CONTÍNUO (DO RELATÓRIO)
# Planta G(s) = -8 / (s^2 + 1.5s - 1)
num_g = [-8]
den_g = [1, 1.5, -1]
G_s = ct.tf(num_g, den_g)

# Parâmetros do Controlador PID (Item III do Relatório)
Kp = 5.0
Ti = 1.2
Td = 0.2
N = 10

# Montagem do Controlador C(s) com Filtro
C_prop = ct.tf([1], [1])
C_int = ct.tf([1], [Ti, 0])
C_der = ct.tf([Td, 0], [Td/N, 1])
C_s = -Kp * (C_prop + C_int + C_der)

# Malha Fechada Contínua de Referência
sys_cl_cont = ct.feedback(C_s * G_s, 1)

# TAREFA 1: DISCRETIZAÇÃO DO CONTROLADOR (BUSCA PELO T MÁXIMO) 
print("--- INICIANDO TAREFA 1: BUSCA PELO T MAXIMO ---")

# Configuração da simulação
t_final = 6.0
limite_erro = 0.025 # 2.5% (dado da questão)

# Loop para encontrar o maior T
T_step = 0.001
T_atual = 0.001
T_maximo_encontrado = T_atual
erro_max_registrado = 0

while True:
    # Discretizar o Controlador via Tustin (Bilinear)
    C_z = ct.sample_system(C_s, T_atual, method='bilinear')
    
    G_z = ct.sample_system(G_s, T_atual, method='zoh')
    
    # Malha Fechada Digital
    sys_cl_disc = ct.feedback(C_z * G_z, 1)
    
    # Simulação Degrau
    time_vect = np.arange(0, t_final, T_atual)
    # Resposta Contínua
    t_cont, y_cont = ct.step_response(sys_cl_cont, T=time_vect)
    # Resposta Discreta
    t_disc, y_disc = ct.step_response(sys_cl_disc, T=time_vect)
    
    # Cálculo do Erro
    erro = np.abs(y_cont - y_disc)
    max_erro_val = np.max(erro)

    if max_erro_val > limite_erro:
        print(f"Parada atingida! T = {T_atual:.4f}s gerou erro de {max_erro_val*100:.2f}%")
        T_maximo_encontrado = T_atual - T_step
        break
    
    T_maximo_encontrado = T_atual
    erro_max_registrado = max_erro_val
    T_atual += T_step

print(f"\n>>> RESULTADO TAREFA 1: Maior T possivel = {T_maximo_encontrado:.4f} s")
print(f">>> Erro maximo registrado: {erro_max_registrado*100:.3f}% (Limite: 2.5%)")

# PLOTAGEM TAREFA 1
C_z_opt = ct.sample_system(C_s, T_maximo_encontrado, method='bilinear')
G_z_opt = ct.sample_system(G_s, T_maximo_encontrado, method='zoh')
sys_cl_opt = ct.feedback(C_z_opt * G_z_opt, 1)
t_vec = np.arange(0, t_final, T_maximo_encontrado)
tc, yc = ct.step_response(sys_cl_cont, T=t_vec)
td, yd = ct.step_response(sys_cl_opt, T=t_vec)
erro_final = yc - yd

plt.figure(figsize=(12, 10))

plt.subplot(2, 1, 1)
plt.title(f"Tarefa 1: Comparacao Contínuo vs Discreto\n(T = {T_maximo_encontrado:.4f}s)") 
plt.plot(tc, yc, 'b-', label='Contínuo (Referencia)')
plt.step(td, yd, 'r--', where='post', label='Discreto (Tustin)')
plt.ylabel('Saída y(t)')
plt.legend(loc='lower right') 
plt.grid(True)

plt.subplot(2, 1, 2)
plt.plot(td, erro_final, 'k')
plt.axhline(limite_erro, color='r', linestyle=':', label='+2.5%')
plt.axhline(-limite_erro, color='r', linestyle=':', label='-2.5%')
plt.ylabel('Erro (y_cont - y_disc)')
plt.xlabel('Tempo (s)')
plt.legend(loc='upper right')
plt.grid(True)

plt.tight_layout()
plt.savefig('tarefa1_resultado.png', dpi=300) 
plt.show()

# TAREFA 2: PROJETO DO CONTROLADOR DIGITAL
print("\n--- INICIANDO TAREFA 2: PROJETO DE CONTROLADOR DIGITAL ---")

print(f"Usando T = {T_maximo_encontrado:.4f}s para o projeto.")
print("Controlador Discreto C(z) obtido (via Tustin sobre o PID projetado):")
print(C_z_opt)

# Verificação das especificações
info = ct.step_info(sys_cl_opt)
print("\nDesempenho do Sistema Digital (Tarefa 2):")
print(f"Tempo de Acomodacao (Settling Time): {info['SettlingTime']:.4f} s")
print(f"Sobressinal (Overshoot): {info['Overshoot']:.2f} %")
print("Erro estacionario: Nulo (devido a acao integral)")

plt.figure(figsize=(10, 8))
plt.title(f"Tarefa 2: Resposta do Sistema Digital\n(T = {T_maximo_encontrado:.4f}s)")
plt.step(td, yd, 'g-', where='post', label='Malha Fechada Digital')
plt.axhline(1.0, color='k', linestyle='--', label='Referência') 
plt.ylabel('Amplitude')
plt.xlabel('Tempo (s)')
plt.grid(True)
plt.legend(loc='lower right')

plt.tight_layout() 
plt.savefig('tarefa2_resultado.png', dpi=300)
plt.show()