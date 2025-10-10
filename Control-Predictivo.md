# Índice
- [1. MPC](#1-MPC-Model-Predict-Control)
    - [1.1. Definiciones](#11-Definiciones)
    - [1.2. Características](#12-Características)
    - [1.3. Elementos](#13-Elementos)
    - [1.4. Tipos de Algoritmos](#14-Tipos-de-Algoritmos)
- [2. DMC](#2-DMC-Dinamic-Matrix-Control)
    - [2.1. Introducción](#21-Introducción)
    - [2.2. Futuro](#22-Futuro)
    - [2.3. Perturbaciones](#23-Perturbaciones)
    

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

<p align="center">
   <img width="800" alt="image" src="https://github.com/user-attachments/assets/5b6e85af-4d69-437d-89ed-16bbe85ab230" />
</p>

- $y_0$: Valor inicial de la salida.
- $g_i$: Respuesta al Escalón.
- $\Delta u$: Variaciones en la entrada
- $i$: Cada una de las barras.

$$
\Huge{{y(t) = y_0 + \sum_{i=1}^{\infty}(g_i \Delta u (t - i))} \tag{2.1.1}}
$$

## 2.2. Futuro
Desde el presente, vemos que pasaría si nos movemos $k$ pasos hacia el futuro.

$$
\Huge{{\hat{y}(\dfrac{t+k}{t})}  \tag{2.1.2}}
$$

Juntando las ecuaciones (2.1.1) y (2.1.2) obtenemos

$$
\Huge{{\hat{y}(\dfrac{t+k}{t}) = y_0 + \sum_{i=1}^{\infty}(g_i \Delta u (t + k - i))} \tag{2.1.3}}
$$

- Si $k-i \> 0$ hablamos de Futuro.
- Si $k-i \< 0$ hablamos de Pasado.

Podemos separar los términos del pasado (segundo sumatorio) y del futuro (primer sumatorio).

$$
\Huge{{\hat{y}(\dfrac{t+k}{t}) = y_0 + \sum_{i=1}^{k}(g_i \Delta u (t + k - i)) + \sum_{i=k+1}^{\infty}(g_i \Delta u (t + k - i))} \tag{2.1.4}}
$$

## 2.3. Perturbaciones
Siempre van a ocurrir perturbaciones en el sistema
- Error de Predicción Actual: Suponemos que el modelo y la planta funcionan igual. Sin embargo, en la planta pueden existir perturbaciones. La diferencia entre la salida real $y_m$ y la salida del modelo $\hat{y}$, serán las perturbaciones. 

<p align="center">
  <img width="600" alt="image" src="https://github.com/user-attachments/assets/328f6387-62b9-4819-9855-2aa3f30234a7" />
</p>

$$
\Huge{{n(t) = y_m(t) - \hat{y}(\dfrac{t}{t})} \tag{2.2.1}}
$$

- Error de Predicción Futura: Va a ser igual

$$
\Huge{{n(t) = \hat{n}(\dfrac{t+k}{t})} \tag{2.2.2}}
$$

Juntamos dichas ecuaciones con la ecuacion (2.1.4)

$$
\Huge{{\hat{y}(\dfrac{t+k}{t}) = y_0 + \sum_{i=1}^{k}(g_i \Delta u (t + k - i)) + \sum_{i=k+1}^{\infty}(g_i \Delta u (t + k - i)) + n(t)} \tag{2.2.3}}
$$

$$
\Huge{{\hat{y}(\dfrac{t+k}{t}) = y_0 + \sum_{i=1}^{k}(g_i \Delta u (t + k - i)) + \sum_{i=k+1}^{\infty}(g_i \Delta u (t + k - i)) + y_m(t) - \hat{y}(\dfrac{t}{t})} \tag{2.2.4}}
$$

Si no introducimos la perturbación, la planta se encuentra en lazo abierto (solo controlamos el modelo el cual no varía ante perturbaciones).

<p align="center">
  <img width="700" alt="image" src="https://github.com/user-attachments/assets/f23b27ed-eec6-4818-b7f7-d3ccd90f138a" />
</p>

Deberemos introducir la perturbación.

<p align="center">
   <img width="700" alt="image" src="https://github.com/user-attachments/assets/d7054166-17ba-4633-957b-24b873024867" />
</p>