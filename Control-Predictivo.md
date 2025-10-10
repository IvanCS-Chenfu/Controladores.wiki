# Índice
- [1. MPC](#1-MPC-Model-Predict-Control)
    - [1.1. Definiciones](#11-Definiciones)
    - [1.2. Características](#12-Características)
    - [1.3. Elementos](#13-Elementos)
    - [1.4. Tipos de Algoritmos](#14-Tipos-de-Algoritmos)
- [2. DMC](#2-DMC-Dinamic-Matrix-Control)
    

# 1. MPC (Model Predict Control)
## 1.1. Definiciones:
- Acción Predictiva: Se actua en el instante actual basándose en la predicción del comportamiento futuro. Ej: Voy de mi casa al trabajo en coche por una ruta determinada (no acción predictiva). Conduciendo hay perturvaciones como: ver un semáforo en rojo, entonces empiezo a frenar para conseguir parar el coche, o un gato cruza la carretera y freno bruscamente (acciones predictivas).

## 1.2. Características
- Utiliza un Modelo Explícito
- Minimiza un Objetivo
- Horizonte Deslizante
## 1.3. Elementos
- Modelo de Predicción (Proceso o Perturbaciones)
- Función Objetivo
- Método para Obtener la Ley de Control
## 1.4. Tipos de Algoritmos
- DMC
- GPC
- UPC


# 2. DMC (Dinamic Matrix Control)
## 2.1. Introducción 
Basada en la respuesta de una planta ante una entrada escalón

<img width="1333" height="363" alt="image" src="https://github.com/user-attachments/assets/5b6e85af-4d69-437d-89ed-16bbe85ab230" />

- $y_0$: Valor inicial de la salida.
- $g_i$: Respuesta al Escalón.
- $\Delta u$: Variaciones en la entrada
- $i$: Cada una de las barras.

$$
{y(t) = y_0 + \sum_{i=1}^{\infty}(g_i \Delta u (t - i))} \tag{2.1}
$$

## 2.2. Futuro
Desde el presente, vemos que pasaría si nos movemos $k$ pasos hacia el futuro.

$$
{\hat{y}(\dfrac{t+k}{t})}  \tag{2.2}
$$

Juntando las ecuaciones (2.1) y (2.2) obtenemos

$$
{\hat{y}(\dfrac{t+k}{t}) = y_0 + \sum_{i=1}^{\infty}(g_i \Delta u (t + k - i))} \tag{2.3}
$$

- Si $k-i \> 0$ hablamos de Futuro.
- Si $k-i \< 0$ hablamos de Pasado.
