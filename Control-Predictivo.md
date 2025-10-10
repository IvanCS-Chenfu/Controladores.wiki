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

