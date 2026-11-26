# Camara y vuelo por trayectoria

Esta carpeta contiene el receptor de imagenes que funciono con NanoCockpit y
los programas de vuelo Crazyflie. Incluye el cliente oficial en `vendor/` y
el transporte `cpx_tcp.py`; se puede mover completa sin el clon CBF_drone.

## Dependencias

```powershell
python -m pip install -r requirements.txt
```

## Camara

Conecta al Wi-Fi del AI-deck. Desde esta carpeta:

```powershell
python -B nanocockpit_viewer.py --host 192.168.4.1 --fps 30 --ev 0.5
```

Tambien puedes ejecutar `.\start_nanocockpit.ps1`.
`+` y `-` ajustan el brillo digital; `0` lo restaura; `Q` cierra.
30 FPS es el objetivo del visor; los FPS efectivos dependen del feed recibido.
El receptor ya esta incluido: no hace falta ejecutar el instalador.

## Vuelo

Revisa la URI y parametros de `config.py`. Los siguientes comandos ejecutan
un vuelo real al conectarse al dron:

```powershell
python run_experiment.py --traj square --ctrl periodic --run 1
python run_experiment.py --traj circle --ctrl hetc --rule 1 --run 1
```

Trayectorias disponibles: `hover`, `circle`, `lemniscate`, `square`, `l_path`.
`trajectories.py` genera referencias; `hetc_trigger.py` decide los envios;
`run_experiment.py` conecta, despega, sigue la trayectoria, aterriza y guarda CSV.
La configuracion copiada mantiene altura 0.5 m y seguimiento de 20 s.
Los nuevos registros se guardan en `data4/` dentro de esta carpeta.

`run_batch.py` ejecuta la matriz de vuelos de `config.py` y
`analyze_results.py` analiza los CSV. No se copiaron vuelos ni resultados previos.

## Verificacion sin volar

```powershell
python -B nanocockpit_viewer.py --self-test
```

Se copiaron los programas de vuelo con su comportamiento existente;
esta copia no incorpora correcciones a los problemas de control detectados
previamente. La preparacion de esta carpeta no ejecuto vuelos.
