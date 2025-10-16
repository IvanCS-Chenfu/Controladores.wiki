# Índice
- [1. MPC](#1-MPC-Model-Predict-Control)
    - [1.1. Definiciones](#11-Definiciones)
    - [1.2. Características](#12-Características)
    - [1.3. Elementos](#13-Elementos)
    - [1.4. Tipos de Algoritmos](#14-Tipos-de-Algoritmos)
- [2. DMC](#2-DMC-Dinamic-Matrix-Control)
    - [2.1. Introducción](#21-Introducción)
    - [2.2. Respuesta a Escalón](#22-Respuesta-a-Escalón)
    - [2.3. Futuro](#23-Futuro)
    - [2.4. Perturbaciones](#24-Perturbaciones)
    - [2.5. Horizonte de Predicción](#25-Horizonte-de-Predicción)
    - [2.6. Función Objetivo o  Costo](#26-Función-Objetivo-o-Costo)
    - [2.7. Pasos](#27-Pasos) 
- [3. GPC](#3-GPC-Generalize-Predictive-Controler)
    - [3.1. Introducción](#31-Introducción)
    - [3.2. Función de Transferencia](#32-Función-de-Transferencia)
    - [3.3. Futuro](#33-Futuro)
    - [3.4. Ecuaciones Diofantinas](#34-Ecuaciones-Diofantinas)
    - [3.5. Función Objetivo o Costo](#35-Función-Objetivo-o-Costo)
    - [3.6. Pasos](#36-Pasos) 
- [4. Restricciones en los Distintos MPC](#4-Restricciones-en-los-Distintos-MPC)
    - [4.1. Introducción](#41-Introducción)
    - [4.2. Incremento en Acción de Control](#42-Incremento-en-Acción-de-Control)
    - [4.3. Señal de Control](#43-Señal-de-Control)
    - [4.4. Salida](#44-Salida)
    - [4.5. Sobreimpulso](#45-Sobreimpulso)
    - [4.6. Monótono Creciente o Decreciente](#46-Monótono-Creciente-o-Decreciente)
    - [4.7. Terminal](#47-Terminal)
- [5. MPC en Espacio de Estados](#5-MPC-en-Espacio-de-Estados)
    - [5.1. Introducción](#51-Introducción)
    - [5.2. Nueva Variable de Estado](#52-Nueva-Variable-de-Estado)
    - [5.3. Futuro](#53-Futuro)
    - [5.4. Función Objetivo o Costo](#54-Función-Objetivo-o-Costo)
- [6. MIMO MPC](#6-MIMO-MPC)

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
- Tenemos un modelo de nuestra planta. Como entrada vamos a atuar con una funcion "Step" y veremos como actúa.
- Una vez visto como actúa, podremos suponer como puede actuar en el futuro.
- Sabiendo como ha actuado en el pasado y como actuará en el futuro, podremos adelantarnos a referencias futuras y actuar mejor manera.

- En resumen, este controlador reacciona al error actual, se anticipa a cambios futuros si los conoce y planifica acciones óptimas (todo esto gracias a utilizar un modelo del Proceso.

## 2.2. Respuesta a Escalón

Actuamos el modelo con una funcón "Step" y vemos como responde. Finalmente, desde que empieza a actuar obtenemos cada $i$ tiempos el valor de la respuesta $g_i$.

<p align="center">
   <img width="800" alt="image" src="https://github.com/user-attachments/assets/fa8224cd-5e56-41e3-9129-87b092b1cbcb" />
</p>

El valor de la respuesta viene dado por la ecuación (2.2.1)

- $y_0$: Valor inicial de la salida.
- $g_i$: Respuesta al escalón en el instante $i$.
- $\Delta u$: Variaciones en la entrada: $\Delta u(t) = U(t) - U(t-1)$

$$
\Huge{{y(t) = y_0 + \sum_{i=1}^{\infty}(g_i \Delta u (t - i))} \tag{2.2.1}}
$$

Esto se puede comprobar de la siguiente manera.

## 2.3. Futuro

Imaginemos que nos econtramos en un tiempo actual anterior a la acción del "Step": $t_act = t_0 - 1$. Si queremos ver cual es la respuesta de nuestro sistema en un instante $t_k = t_act + k$, vamos a utilizar la ecuación (2.2.1).

Veamos primero el valor de $\Delta u$.

$\Huge{\Delta u(t) = U(t) - U(t-1)}$

Como nos encontramos en un escalón, **$\Delta u(t) = 1$ cuando $t = t_0$, en otro momento  $\Delta u(t) = 0$**.

Utilicemos la ecuación (2.2.1) para ver la respuesta en tiempos futuros.

- Primero: $t_k = t_1 = t_act + 1 = t_0 - 1 + 1 = t_0$.

$$
\Huge{y(t_0) = (g_1 \Delta u (t_0 - 1)) + (g_2 \Delta u (t_0 - 2))+ (...) = 0}
$$

- Segundo: $t_k = t_2 = t_act + 2 = t_0 - 1 + 2 = t_0 + 1$.

$$
\Huge{y(t_0 + 1) = (g_1 \Delta u (t_0)) + (g_2 \Delta u (t_0 - 1)) + (g_3 \Delta u (t_0 - 2)) + (...) = g_1}
$$

- Tercero: $t_k = t_3 = t_act + 3 = t_0 - 1 + 3 = t_0 + 2$.

$$
\Huge{y(t_0 + 2) = (g_1 \Delta u (t_0 + 1)) + (g_2 \Delta u (t_0)) + (g_3 \Delta u (t_0 - 1)) + (...) = g_2}
$$

Vemos como la ecuación (2.2.1) tiene sentido.

Siendo $k$ el instante de tiempo futuro en el que queremos ver la respuesta, podemos sacar la siguiente ecuación.

$$
\Huge{{y(t + k) = \sum_{i=1}^{\infty}(g_i \Delta u (t + k - i))} \tag{2.3.1}}
$$

Sabiendo que si $t_act + k - i > t_act$ estamos hablando de tiempos futuros y si $t_act + k - i < t_act$ hablamos de tiempos pasados:

- Si $k-i \> 0$ hablamos de Futuro.
- Si $k-i \< 0$ hablamos de Pasado.

Esto puede hacer que la ecuación (2.3.1) se pueda dividir en dos sumatorios (el primero es la acción $u(t)$ en tiempos futuros y el segundo en tiempos pasados).

$$
\Huge{{y(t + k) = \sum_{i=1}^{k}(g_i \Delta u (t + k - i)) + \sum_{i=k+1}^{\infty}(g_i \Delta u (t + k - i))} \tag{2.3.2}}
$$


## 2.4. Perturbaciones
Siempre van a ocurrir perturbaciones en el sistema.

- Error de Predicción Actual: Suponemos que el modelo y la planta funcionan igual. Sin embargo, en la planta pueden existir perturbaciones. La diferencia entre la salida real $y_m$ y la salida del modelo $\hat{y}$, serán las perturbaciones. 

<p align="center">
  <img width="600" alt="image" src="https://github.com/user-attachments/assets/328f6387-62b9-4819-9855-2aa3f30234a7" />
</p>

$$
\Huge{{n(t) = y_m(t) - y(t)} \tag{2.4.1}}
$$

- Error de Predicción Futura: Va a ser igual

$$
\Huge{{n(t) = n(t+k)} \tag{2.4.2}}
$$

Juntamos dichas ecuaciones con la ecuacion (2.3.2)

$$
\Huge{{y(t+k) = \sum_{i=1}^{k}(g_i \Delta u (t + k - i)) + \sum_{i=k+1}^{\infty}(g_i \Delta u (t + k - i)) + n(t)} \tag{2.4.3}}
$$

$$
\Huge{{y(t+k) = \sum_{i=1}^{k}(g_i \Delta u (t + k - i)) + \sum_{i=k+1}^{\infty}(g_i \Delta u (t + k - i)) + y_m(t) - y(t)} \tag{2.4.4}}
$$

Si no introducimos la perturbación, la planta se encuentra en lazo abierto (solo controlamos el modelo el cual no varía ante perturbaciones).

<p align="center">
  <img width="700" alt="image" src="https://github.com/user-attachments/assets/f23b27ed-eec6-4818-b7f7-d3ccd90f138a" />
</p>

Deberemos introducir la perturbación.

<p align="center">
   <img width="700" alt="image" src="https://github.com/user-attachments/assets/d7054166-17ba-4633-957b-24b873024867" />
</p>

Problema: $n(t)$ tiene tanto elementos del pasado como del futuro y nosotros queremos separar en la ecuación $y(t+k)$ los elementos del pasado con los del futuro. ¿?¿?¿?¿?¿?¿?

### 2.4.4. Operaciones Matemáticas

$$
\Huge{{y(t+k) = \sum_{i=1}^{k}(g_i \Delta u (t + k - i)) + \sum_{i=k+1}^{\infty}(g_i \Delta u (t + k - i)) + y_m(t) - y(t)} \tag{2.4.4}}
$$

$$
\Huge{{y(t) = \sum_{i=1}^{\infty}(g_i \Delta u (t - i))} \tag{2.2.1}}
$$

$$
\Huge{{\hat{y_p} = y_m(t) + \sum_{i=k+1}^{\infty}(g_i \Delta u (t + k - i)) - y(t)} \tag{2.4.5}}
$$

$$
\Huge{\hat{y_p} = y_m(t) + \sum_{i=k+1}^{\infty}(g_i \Delta u (t + k - i)) - \sum_{i=1}^{\infty}(g_i \Delta u (t - i))}
$$

$$
j = i - k
$$

$$
\Huge{\hat{y_p} = y_m(t) + \sum_{j=1}^{\infty}(g_{j+k} \Delta u (t -j)) - \sum_{i=1}^{\infty}(g_i \Delta u (t - i))}
$$

$$
\Huge{\hat{y_p} = y_m(t) + \sum_{j=1}^{\infty}(g_{j+k} \Delta u (t -j)) - \sum_{j=1}^{\infty}(g_j \Delta u (t - j))}
$$

$$
\Huge{\hat{y_p} = y_m(t) + \sum_{j=1}^{\infty}((g_{j+k}-g_j) \Delta u (t -j))}
$$

<p align="center">
   <img width="800" alt="image" src="https://github.com/user-attachments/assets/d4abab37-cda2-45e6-af85-bfeb8bba5f31" />
</p>

$$
\Huge{{\hat{y_p} = y_m(t) + \sum_{j=1}^{M}((g_{j+k}-g_j) \Delta u (t -j))} \tag{2.4.6} }
$$

$$
\Huge{{y(t+k) = \sum_{i=1}^{k}(g_i \Delta u (t + k - i))} + y_m(t) + \sum_{j=1}^{M}((g_{j+k}-g_j) \Delta u (t -j))\tag{2.4.7}}
$$

## 2.5. Horizonte de Predicción
Vamos a mirar el tiempo desde $t + 1$ hasta $t+P$. Es decir, $k \in [1 , P]$

<p align="center">
   <img width="500" alt="image" src="https://github.com/user-attachments/assets/e0246dbf-9087-4873-8745-dd05e4e63d0b" />
</p>

### 2.5.1. Operaciones Matemáticas (Matrices)

$$
\Huge{{y(t+k) = \sum_{i=1}^{k}(g_i \Delta u (t + k - i))} + y_m(t) + \sum_{j=1}^{M}((g_{j+k}-g_j) \Delta u (t -j))\tag{2.4.7}}
$$

$$
\Huge{{f(t+k) = y_m(t) + \sum_{j=1}^{M}((g_{j+k}-g_j) \Delta u (t -j))}\tag{2.5.1}}
$$

$$
\Huge{y(t+k) = \sum_{i=1}^{k}(g_i \Delta u (t + k - i)) + f(t+k)}
$$

$$
\Huge{y(t+1) = g_1 \Delta u (t) + f(t+1)}
$$

$$
\Huge{y(t+2) = g_1 \Delta u (t + 1) + g_2 \Delta u (t) + f(t+2)}
$$

$$
\Huge{y(t+3) = g_1 \Delta u (t+2) + g_2 \Delta u (t+1) + g_3 \Delta u (t) + f(t+3)}
$$

$$
\Huge{y(t+P) = g_1 \Delta u (t+P-1) + g_2 \Delta u (t+P-2) + ... + f(t+P)}
$$

$$
\Huge{
\begin{bmatrix}
\hat{y}(\dfrac{t+1}{t}) \\
\hat{y}(\dfrac{t+2}{t}) \\
\vdots \\
\hat{y}(\dfrac{t+P}{t})
\end{bmatrix}=\hat{Y}
}
$$

$$
\Huge{
\begin{bmatrix}
g_1 & 0 & \cdots & 0 \\
g_2 & g_1 & \cdots & 0 \\
\vdots & \vdots & \ddots & \vdots \\
g_P & g_{P-1} & \cdots & g_1
\end{bmatrix}=G
}
$$

$$
\Huge{
\begin{bmatrix}
\Delta u (t) \\
\Delta u (t+1) \\
\vdots \\
\Delta u (t+P-1)
\end{bmatrix}=U
}
$$

$$
\Huge{
\begin{bmatrix}
f(t+1) \\
f(t+2) \\
\vdots \\
f(t+P)
\end{bmatrix}=F
}
$$

$$
\Huge{{\hat{Y} = G * U + F}\tag{2.5.2}}
$$

<p align="center">
   <img width="800" alt="image" src="https://github.com/user-attachments/assets/ff62505b-b8d4-48d7-8677-606aca7f07ab" />
</p>

## 2.6. Función Objetivo o Costo
La meta de esta función objetivo es seguir referencias futuras y ponderar el esfuerzo de control. La primera parte es la diferencia entre las referencias dadas y el valor del modelo tanto ahora como en el futuro (queremos que la diferencia sea 0). La segunda parte es la señal de control (queremos que la señal de control sea mínima para que tenga que realizar el menor esfuerzo posible).

- $\delta(j)$: Peso de la Función de Predicción.
- $W(t + j)$: Referencias futuras. Setpoints del futuro (si no sé los setpoints futuros entonces $W$ es igual mi referencia actual).
- $\lambda(j)$: Peso de la Función de Control.
- $N$: Horizonte de Control.

$$
\Huge{{J = \sum_{j=1}^{P}(\delta(j) \ [y(t+j) - W(t+j)]²) \ + \ \sum_{j=1}^{N}(\lambda(j) \ [\Delta u (t + j - 1)]²)}\tag{2.6.1}}
$$

$\Delta u$ se mide en el instante anterior a $y$ ya que al incrementar $U$ no veremos los cambios en ese mismo momento, sino que empezaremos a verlos en el siguiente instante.

### 2.6.1. Operaciones Matemáticas (Matrices)

$$
\Huge{
\begin{bmatrix}
\hat{y}(\dfrac{t+1}{t})-W(t+1) \\
\hat{y}(\dfrac{t+2}{t})-W(t+2) \\
\vdots \\
\hat{y}(\dfrac{t+P}{t})-W(t+P)
\end{bmatrix}=(\hat{Y}-W)
}
$$

$$
\Huge{
\begin{bmatrix}
\delta_1 & 0 & \cdots & 0 \\
0 & \delta_1  & \cdots & 0 \\
\vdots & \vdots & \ddots & \vdots \\
0 & 0 & \cdots & \delta_1 
\end{bmatrix}=\delta 
}
$$

$$
\Huge{{J = {(\hat{Y}-W)}^\top \delta \ (\hat{Y}-W) + \lambda U^\top U}\tag{2.6.2}}
$$

$$
\Huge{{J = {(G * U + F - W)}^\top \delta \ (G * U + F - W) + \lambda U^\top U}\tag{2.6.3}}
$$

Minimizamos J : $\dfrac{\partial J}{\partial U} = 0$

$$
\Huge{J = (U^\top * G^\top + {(F - W)}^\top) \delta \ (G * U + F - W) + \lambda U^\top U}
$$

$$
\Huge{J = [(U^\top * G^\top) \delta \ (G * U) + (U^\top * G^\top) \delta \ (F - W) + {(F - W)}^T \delta \ (G * U) + {(F - W)}^\top \delta \ (F - W)] + \lambda U^\top U}
$$

$$
\Huge{J = [(U^\top * G^\top) \delta \ (G * U) + 2 * {(F - W)}^T \delta \ (G * U) + {(F - W)}^\top \delta \ (F - W)] + \lambda U^\top U}
$$

$$
\Huge{J = U^\top * (G^\top \delta \ G + \lambda I) * U + 2 * {(F - W)}^T \delta \ (G * U) + {(F - W)}^\top \delta \ (F - W)}
$$

$$
\Huge{\dfrac{\partial X}{\partial A} (X^\top * A * X) = 2 * A * X}
$$

$$
\Huge{{\dfrac{\partial J}{\partial U} = 2 * (G^\top \delta \ G + \lambda I) * U + 2 * {(F - W)}^T \delta \ G = 0}\tag{2.6.4}}
$$

$$
\Huge{{\Delta U = {(G^\top \delta \ G + \lambda I)}^{-1} * G^\top {\lambda}^\top (W - F) }\tag{2.6.5}}
$$

En la matriz dada por la ecuacion (2.4.5), $(W - F)$ es lo único que varía. Por eso, para obtener $\Delta U$ nos quedaremos solo con la primera fila de dicha matriz.


## 2.7. Pasos
- Obtengo el Modelo del Sistema Discreto.
- Realizo el Step.
- Obtengo matriz G.
- Calculo $K = {(G^\top \delta \ G + \lambda I)}^{-1} * G^\top {\lambda}^\top $.
- Leo la salida de la planta $y(t)$.
- Calculo el vector de respuesta libre $f(t+k) = y_m(t) + \sum_{j=1}^{M}((g_{j+k}-g_j) \Delta u (t -j))$.
- Calculo $\Delta U = K * (W - F)$ (primera fila). Para que el controlador se adelante, le doy las referencias futuras en vez de las actuales.
- Calculo $U = U_{anterior} + \Delta U$.


Tenemos
# 3. GPC (Generalized Predictive Controler)
## 3.1. Introducción 
- Es prácticamente igual que el método DMC anterior, sin embargo, se utiliza la función de transferencia discreta diréctamente (no la respuesta ante una acción "Step").
- La función objetivo es la misma.

## 3.2. Función de Transferencia

Tenemos la función de transferencia del modelo dada por:

$$
\Huge{{y(k) = \dfrac{B(z^{-1})}{A(z^{-1})} * u(k-1)}\tag{3.2.1}}
$$

Pasando el denominador al otro lado de la igualdad y sumandole una perturbación, tenemos la siguiente ecuación.

$$
\Huge{{A(z^{-1}) * y(k) = B(z^{-1}) * u(k-1) + C(z^{-1}) * \dfrac{\varepsilon(k)}{\Delta}}\tag{3.2.2}}
$$

- Polinomio Denominador: $A(z^{-1}) = 1 + a_1(z^{-1}) + a_2(z^{-2}) + a_3(z^{-3}) + ...$.
- Polinomio Numerador: $B(z^{-1}) = b_0 + b_1(z^{-1}) + b_2(z^{-2}) + b_3(z^{-3}) + ...$.
- Polinomio Perturbación: $A(z^{-1}) = c_0 + c_1(z^{-1}) + c_2(z^{-2}) + c_3(z^{-3}) + ...$.
- Ruido blanco de Media Nula: $\varepsilon(k)$.
- Integrador: $\Delta = 1 - z^{-1}$

$u$ se mide en el instante anterior a $y$ ya que al incrementar $u$ no veremos los cambios en ese mismo momento, sino que empezaremos a verlos en el siguiente instante.

Finalmente pasamos multiplicamos la ecuación (3.2.2) por $\Delta$.

$$
\Huge{\Delta A(z^{-1}) * y(k) = B(z^{-1}) * \Delta u(k-1) + C(z^{-1}) * \varepsilon(k)}
$$

$$
\Huge{{\tilde{A}(z^{-1}) * y(k) = B(z^{-1}) * \Delta u(k-1) + C(z^{-1}) * \varepsilon(k)}\tag{3.2.3}}
$$


## 3.3. Futuro
La idea es obtener una ecuación de $y(k+j)$.

Sabiendo que $\tilde{A}(z^{-1}) = 1 + \tilde{a_1}(z^{-1}) + \tilde{a_2}(z^{-2}) + \tilde{a_3}(z^{-3}) + ...$, podemos deducir lo siguiente:

$$
\Huge{{\tilde{A}(z^{-1}) * y(k) = y(k) + (\tilde{A}(z^{-1}) - 1) * y(k)}\tag{3.3.1}}
$$

Sabiendo que $z^{-1}*x(k) = x(k-1)$ y aplicando la ecuación (3.3.1):

$$
\Huge{y(k) = -(\tilde{A}(z^{-1}) - 1) * y(k) + B(z^{-1}) * \Delta u(k-1) + C(z^{-1}) * \varepsilon(k)}
$$

$$
\Huge{{y(k) = - \tilde{a_1}y(k-1) - \tilde{a_2}y(k-2) - ... + b_0u(k-1) + b_1u(k-2) + ... + c_0\varepsilon(k) + c_1\varepsilon(k-1) + ...}\tag{3.3.2}}
$$

La ecuación (3.3.2) se puede utilizar cambiando $k$ por $k+j$. Casi todos los términos $y$ de un instante vienen dados por valores de instantes anteriores. Casi todos excepto la perturbación $\varepsilon$ que hay que utilzar la de ese mismo instante. Si queremos ver el futuro $k+j$, al no saber la perturbación en instantes futuros, se utiliza la media, que es 0.

## 3.4. Ecuaciones Diofantinas
Dividimos 1 entre el polinomio $\tilde{A}(z^{-1})$.

<p align="center">
   <img width="600" alt="image" src="https://github.com/user-attachments/assets/fec3d2c4-dd7c-4dbf-97bd-77a866a80bcb" />
</p>

Esto es util para obtener el cociente $E_j$ y el resto $F_j*z^{-j}$, los cuales utilizaremos a continuación.

<p align="center">
   <img width="500" alt="image" src="https://github.com/user-attachments/assets/aa33fbf8-ff11-4934-8027-c362300faf92" />
</p>

### 3.4.1. Operaciones Matemáticas

$$
\Huge{{\tilde{A}(z^{-1}) * y(k+j) = B(z^{-1}) * \Delta u(k+j-1) + C(z^{-1}) * \varepsilon(k+j)}\tag{3.4.1}}
$$

$$
\Huge{{\tilde{A}E_j * y(k+j) = E_jB * \Delta u(k+j-1) + CE_j * \varepsilon(k+j)}\tag{3.4.2}}
$$

$$
\Huge{(1-F_j*z^{-j}) * y(k+j) = E_jB * \Delta u(k+j-1) + CE_j * \varepsilon(k+j)}
$$

$$
\Huge{y(k+j) - (F_j*z^{-j}) * y(k+j) = E_jB * \Delta u(k+j-1) + CE_j * \varepsilon(k+j)}
$$

$$
\Huge{y(k+j) - F_j * y(k) = E_jB * \Delta u(k+j-1) + CE_j * \varepsilon(k+j)}
$$

$$
\Huge{y(k+j)  = F_j * y(k) + E_jB * \Delta u(k+j-1) + CE_j * \varepsilon(k+j)}
$$

$$
\Huge{{\hat{y}(k+j)  = F_j * y(k) + E_jB * \Delta u(k+j-1)}\tag{3.4.3}}
$$

El polinomio $E_jB$ se conoce como $G_j(z^{-1})$ y su casualidad es que cada elemento del polinomio es uno de los coeficientes de la matriz $G$ en el método DMC. 

<p align="center">
   <img width="500" alt="image" src="https://github.com/user-attachments/assets/15ce45c5-716b-4dd6-bf14-17de31437944" />
</p>

Finalmente tenemos la misma ecuación que en método DMC.

$$
\Huge{{\hat{y} = G \Delta u(k+j-1) + f}\tag{3.4.4}}
$$

- La matriz $G$ no es $G_j(z^{-1})$, $G_j(z^{-1})$ es un vector y hay que utilizar sus elementos para formar la matriz:

<p align="center">
   <img width="250" alt="image" src="https://github.com/user-attachments/assets/a5a03a73-c3a2-41ce-9c54-44ac71badfe3" />
</p>

Esta $f$ no es solo $F_j * y(k)$, también se ecuentran términos devidos a ceros en la función de transferencia $G'(z^{-1}) * \Delta u (k-1)$. Estos términos tienen que ver con las acciones pasadas.

$$
\Huge{{f = F_j * y(k) + G'(z^{-1}) * \Delta u (k-1)}\tag{3.4.5}}
$$

En el calculo de $G'(z^{-1})$, se sigue lo siguiente:

$$
\Huge{
\begin{bmatrix}
z G_1(z^{-1}) \\
z² G_2(z^{-1}) \\
z³ G_3(z^{-1}) \\
\vdots
\end{bmatrix}=(G'(z^{-1}))
}
$$

Cada columna de $G'(z^{-1})$ es el resultado de los $N_2 - N_1$ elementos del vector resultado $G_j = E_j * B$. El $z^i$ significa que de lo elementos del vector $G_j$ se empiezan a obtener los datos eliminando los $i$ elementos.

**Hay que tener mucho cuidado al calcular F y G'. Todos los elementos $z^i$ son movimientos en columnas de las matrices.**

## 3.5. Función Objetivo o Costo
Es prácticamente la misma ecuación que en el método DMC.

$$
\Huge{{J = \sum_{j=N_1}^{N_2}(\delta(j) \ [y(t+j) - W(t+j)]²) \ + \ \sum_{j=1}^{N_u}(\lambda(j) \ [\Delta u (t + j - 1)]²)}\tag{2.6.1}}
$$

$$
\Huge{{\Delta U = {(G^\top \delta \ G + \lambda I)}^{-1} * G^\top {\lambda}^\top (W - F) }\tag{2.6.5}}
$$

## 3.6. Pasos
- Obtengo el Modelo del Sistema Discreto (Función de Transferencia).
- Obtengo matriz G.
- Calculo $K = {(G^\top \delta \ G + \lambda I)}^{-1} * G^\top {\lambda}^\top $.
- Leo la salida de la planta $y(t)$.
- Calculo el vector de respuesta libre $f$
- Calculo $\Delta U = K * (W - F)$ (primera fila). Para que el controlador se adelante, le doy las referencias futuras en vez de las actuales.
- Calculo $U = U_{anterior} + \Delta U$.



# 4. Restricciones en los Distintos MPC

## 4.1. Introducción

En nuestros sitemas, a veces estamos sujetos a restricciones (la salida no puede ser mayor a un valor, el actuador no puede actuar hasta tanto...).

Esto se puede aplicar en los distintos modelos MPC de la siguiente manera.

Cambiaremos la ecuación de costo:

$$
\Huge{{J = {min}_x \dfrac{1}{2} \ x^\top H \ x + {f_o}^\top}\tag{4.1.1}}
$$

$$
\Huge{{H = G^\top Q_{\delta} \ G + Q_{\lambda}}\tag{4.1.2}}
$$

$$
\Huge{{f_o = {(f-w)}^\top Q_{\delta} \ G}\tag{4.1.3}}
$$

Esta ecuación está sujeta a dos restricciones

$$
\Huge{Ax \le b}
$$

$$
\Huge{A_{eq}X = b_{eq}}
$$

**¿?¿?¿?¿?¿?¿**

La intención es obtener las matrices $A$ y $b$ (o $A_{eq}$ y $b_{eq}$ en el último caso) de tus restricciones.
Finalmente se llamará a la función de Matlab ```x = quadprog(H,F_o,A,b,A_eq,B_eq)```, donde ```x(1)``` será igual a $\Delta u$.

Un consejo es realizar la acción restritctiva entre dos umbrales (desde que hay un cambio de referencia hasta que se estabiliza) con el fin de ahorrar tiempo computacional.

## 4.2. Incremento en Acción de Control
$$
\Huge{{u_{min} \le \Delta u \le u_{max}}\tag{4.2.1}}
$$

Empecemos con $\Delta u \le u_{max}$.

$$
\Huge{\Delta u \le u_{max}}
$$

$$
\Huge
{I*
\begin{bmatrix}
\Delta u (k) \\
\Delta u (k + 1) \\
\vdots \\
\Delta u (k + N_u -1)
\end{bmatrix}
\le
\begin{bmatrix}
u_{max} \\
u_{max}\\
\vdots \\
u_{max}
\end{bmatrix}
}
$$

$$
\Huge{{I * \Delta u \le 1u_{max}}\tag{4.2.2}}
$$

Sigamos con $u_{min} \le \Delta u$.

$$
\Huge{u_{min} \le \Delta u}
$$

$$
\Huge
{I*
\begin{bmatrix}
\Delta u (k) \\
\Delta u (k + 1) \\
\vdots \\
\Delta u (k + N_u -1)
\end{bmatrix}
\ge
\begin{bmatrix}
u_{min} \\
u_{min}\\
\vdots \\
u_{min}
\end{bmatrix}
}
$$

$$
\Huge
{-I*
\begin{bmatrix}
\Delta u (k) \\
\Delta u (k + 1) \\
\vdots \\
\Delta u (k + N_u -1)
\end{bmatrix}
\le
-\begin{bmatrix}
u_{min} \\
u_{min}\\
\vdots \\
u_{min}
\end{bmatrix}
}
$$

$$
\Huge{{-I * \Delta u \le -1u_{min}}\tag{4.2.3}}
$$

Juntar ambas desigualdades.

$$
\Huge
{{
\begin{bmatrix}
I \\
-{I}
\end{bmatrix}
\Delta u
\le
\begin{bmatrix}
1u_{max} \\
-{1u_{min}}
\end{bmatrix}
}\tag{4.2.4}}
$$

## 4.3. Señal de Control

$$
\Huge{{u_{min} \le u(k) \le u_{max}}\tag{4.3.1}}
$$

$$
\Huge{u(k) = u(k-1) + \Delta u(k)}
$$

$$
\Huge{u(k+1) = u(k-1) + \Delta u(k) + \Delta u(k+1)}
$$

$$
\Huge{u(k+2) = u(k-1) + \Delta u(k) + \Delta u(k+1) + \Delta u(k+2)}
$$

$$
\Huge
{{
1u_{min} \le
\ \begin{bmatrix}
1 & 0 & \ldots & 0 \\
1 & 1 & \ldots & 0 \\
\vdots & \vdots & \ddots & \vdots \\
1 & 1 & \ldots & 1
\end{bmatrix}
\
*
\ 
\begin{bmatrix}
\Delta u (k) \\
\Delta u (k + 1) \\
\vdots \\
\Delta u (k + N_u -1)
\end{bmatrix}
+
1(u (k-1)) \le 1u_{max}
}\tag{4.3.2}}
$$

$$
\Huge
{
1u_{min} - 1(u (k-1)) \le
T
\ \begin{bmatrix}
\Delta u (k) \\
\Delta u (k + 1) \\
\vdots \\
\Delta u (k + N_u -1)
\end{bmatrix}
\le 1u_{max} - 1(u (k-1))
}
$$

$$
\Huge
{{
\begin{bmatrix}
T \\
-{T}
\end{bmatrix}
\Delta u
\le
\begin{bmatrix}
1u_{max} - 1(u (k-1) \\
-1u_{min} + 1(u (k-1)
\end{bmatrix}
}\tag{4.3.3}}
$$

## 4.4. Salida

$$
\Huge{{y_{min} \le y(k) \le y_{max}}\tag{4.4.1}}
$$

$$
\Huge{{y = G \Delta u + f}\tag{4.4.1}}
$$

$$
\Huge{{1y_{min} \le G \Delta u + f \le 1y_{max}}\tag{4.4.2}}
$$

$$
\Huge{{1y_{min} - f \le G \Delta u \le 1y_{max} - f}\tag{4.4.3}}
$$

$$
\Huge
{{
\begin{bmatrix}
G \\
-{G}
\end{bmatrix}
\Delta u
\le
\begin{bmatrix}
1y_{max} - f \\
-1y_{min} + f
\end{bmatrix}
}\tag{4.4.4}}
$$

## 4.5. Sobreimpulso
Es diferente al resto. Lo que queremos es que si la nueva referencia es mayor a la anterior, la salida $y(k)$ no supere a la referencia $w(k)$. En el caso contrario (la referencia nueva es menor a la anterior), que $y(k) no sea inferior a $w(k)$.
**No se deben realizar las restricciones a la vez (juntar ambas matrices en una), dependiendo de las referencias o se realizará una u otra.**

$$
\Huge{{y(k) \le w(k)}\tag{4.5.1}}
$$

$$
\Huge{G \Delta u + f \le w(k)}
$$

$$
\Huge{{G \Delta u \le w(k) - f}\tag{4.5.2}}
$$

$$
\Huge{{y(k) \ge w(k)}\tag{4.5.3}}
$$

$$
\Huge{{-G \Delta u \le -w(k) + f}\tag{4.5.4}}
$$

## 4.6. Monótono Creciente o Decreciente

Pasa igual que en la anterior. Si la referencia actual es mayor que la anterior $y(k+j-1) \le y(k+j)$. En el caso contrario $y(k+j-1) \ge y(k+j)$.

$$
\Huge{{y(k+j-1) \le y(k+j)}\tag{4.6.1}}
$$

$$
\Huge
{
\begin{bmatrix}
y(k+N_1-1) \\
y(k+N_1) \\
y(k+N_1+1) \\
\ldots \\
y(k+N_2-1) \\
\end{bmatrix}
\
\le
\
\begin{bmatrix}
y(k+N_1) \\
y(k+N_1+1) \\
y(k+N_1+2) \\
\ldots \\
y(k+N_2) \\
\end{bmatrix}
}
$$

$$
\Huge{{z^{-1}(G \Delta u + f) \le G \Delta u + f}\tag{4.6.2}}
$$

$$
\Huge{{(z^{-1}G - G) * \Delta u \le f - z^{-1}f}\tag{4.6.3}}
$$

$$
\Huge{{y(k+j-1) \ge y(k+j)}\tag{4.6.4}}
$$

$$
\Huge{{(G - z^{-1}G) * \Delta u \le z^{-1}f - f }\tag{4.6.5}}
$$

## 4.7. Terminal
Queremos que al final de nuestro horizonte $k+N_2$ tengamos la siguiente igualdad

$$
\Huge{{y(k+N_2) = w(k+N_2)}\tag{4.7.1}}
$$

Dado $\tilde{X}$ igual a la última fila de la matriz $X$.

$$
\Huge{{\tilde{Y} = \tilde{W}}\tag{4.7.2}}
$$

$$
\Huge{\tilde{G} * \Delta u + \tilde{f} = \tilde{W}}
$$

$$
\Huge{{\tilde{G} * \Delta u = \tilde{W} - \tilde{f}}\tag{4.7.3}}
$$



# 5. MPC en Espacio de Estados
## 5.1. Introducción
Un Espacio de Estados viene dado por la siguiente expresión (suponiendo que la salida $y(k)$ no depende de la señal de control $u(k)$:

$$
\Huge{{x(k+1) = Ax(k) + Bu(k)}\tag{5.1.1}}
$$

$$
\Huge{{y(k) = Cx(k)}\tag{5.1.2}}
$$

## 5.2. Nueva Variable de Estado

Vamos a expresarlas variables de estado $x(k)$ y de control $u(k)$ como diferencias.

$$
\Huge{{\Delta x(k+1) = A \Delta x(k) + B \Delta u(k)}\tag{5.2.1}}
$$

$$
\Huge{y(k+1) - y(k) = C \Delta x(k+1)}
$$

$$
\Huge{{y(k+1) = C \Delta x(k+1) + y(k)}\tag{5.2.2}}
$$

$$
\Huge{{y(k+1) = CA \Delta x(k) + CB \Delta u(k) + y(k)}\tag{5.2.3}}
$$

Nuestra nueva variable de estado será la siguiente:

$$
\Huge{{
x(k) =
\begin{bmatrix}
{\Delta x(k)}^\top \\
y(k)
\end{bmatrix}
}\tag{5.2.4}}
$$

Por lo que nuestra nuevas ecuaciones (5.1.1) y (5.1.2) son:

$$
\Huge{{
\begin{bmatrix}
\Delta x(k+1) \\
y(k+1)
\end{bmatrix}
\=
\begin{bmatrix}
A & 0 \\
CA & 1
\end{bmatrix}
*
\begin{bmatrix}
\Delta x(k) \\
y(k)
\end{bmatrix}
+
\begin{bmatrix}
B \\
CB
\end{bmatrix}
*
\Delta u(k)
}\tag{5.2.5}}
$$

$$
\Huge{{
y(k)
\=
\begin{bmatrix}
0 & 1
\end{bmatrix}
*
\begin{bmatrix}
\Delta x(k) \\
y(k)
\end{bmatrix}
}\tag{5.2.6}}
$$

**A partir de este momento, nuestro nuevo Espacio de Estados es el dado por las ecuaciones (5.2.5) y (5.2.6)**

## 5.3. Futuro
Observemos que pasa si en nuestro nuevo espacio de estados vamos calculando los distinso $x(k+j)$.

$$
\Huge{{x(k+1) = Ax(k) + B \Delta u(k)}\tag{5.3.1}}
$$

$$
\Huge{x(k+2) = A²x(k) + AB \Delta  u(k) + B \Delta u(k+1)}
$$

$$
\Huge{x(k+3) = A³x(k) + A²B \Delta u(k) + AB \Delta u(k+1) + B \Delta u(k+2)}
$$

$$
\Huge{{x(k+N_P) = A^{N_P}x(k) + A^{N_P-1}B \Delta u(k) + A^{N_P-2}B \Delta u(k+1) + \ldots + A^{N_P-N_C}B \Delta u(k+N_C-1)}\tag{5.3.2}}
$$

Ahora observaremos lo mismo pero de la salida de nuestro sistema.

$$
\Huge{{y(k+1) = Cx(k+1)}\tag{5.3.3}}
$$

$$
\Huge{y(k+1) = CAx(k) + CB \Delta u(k)}
$$

$$
\Huge{y(k+2) = CA²x(k) + CAB \Delta u(k) + CB \Delta u(k+1)}
$$

$$
\Huge{y(k+2) = CA³x(k) + CA²B \Delta u(k) CAB \Delta u(k+1) + CB \Delta u(k+2)}
$$

$$
\Huge{{y(k+N_P) = CA^{N_P}x(k) + CA^{N_P-1}B \Delta u(k) CA^{N_P-2}B \Delta u(k+1) + \ldots + CA^{N_P-N_C}B \Delta u(k+N_C-1)}\tag{5.3.4}}
$$

Una vez sabido esto tenemos la siguiente ecuación:

$$
\Huge{{Y = Fx(k) + G\Delta U}\tag{5.3.4}}
$$

$$
\Huge
{
Y=
\begin{bmatrix}
y(k+1) & y(k+2) & \ldots & y(k+N_P)
\end{bmatrix}^\top
}
$$

$$
\Huge
{
\Delta U=
\begin{bmatrix}
\Delta u(k) & \Delta u(k+1) & \ldots & \Delta u(k+N_C-1)
\end{bmatrix}^\top
}
$$

$$
\Huge
{
F=
\begin{bmatrix}
CA & CA² & \ldots & CA^{N_P}
\end{bmatrix}^\top
}
$$

$$
\Huge
{
F=
\begin{bmatrix}
CB & 0 & 0 & \ldots & 0 \\
CAB & CB & 0 & \ldots & 0 \\
CA²B & CAB & CB & \ldots & 0 \\
\vdots & \vdots & \vdots & \ddots & \vdots \\
CA^{N_p-1}B & CA^{N_p-2}B & CA^{N_p-3}B & \ldots & CB
\end{bmatrix}
}
$$

**¿?¿?¿¿?¿?¿? Juraría que siempre N_P = N_C, o al menos en estos ejemplos**

## 5.4. Función Objetivo o Costo
Es la misma de siempre, por lo que $\Delta u$ se obtiene de la misma manera.

$$
\Huge{{J = {(\hat{Y}-W)}^\top \delta \ (\hat{Y}-W) + \lambda U^\top U}\tag{2.6.2}}
$$

# 6. MIMO MPC
## 6.1. Introducción
Un sistema MIMO es un sistema de Multiples Entradas y Múltiples Salidas.

Muchas veces, cada entrada no afecta solamente a su salida por lo que no se puede controlar por separado (por ejemplo, controlar la temperatura afecta a la presión). Por ello, si queremos controlar cada variable por separado, debemos saber como afecta cada entrada a todas las salidas.

<p align="center">
   <img width="600" alt="image" src="https://github.com/user-attachments/assets/b9aba0d6-e3b9-43dc-bb92-6c19a4206549" />
</p>