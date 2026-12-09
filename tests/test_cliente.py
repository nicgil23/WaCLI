"""Tests del cliente (src/wacli/cliente.py) con terminal, procesos y LEDs de mentira.

Ejecutar (en el PC):  python -m unittest discover -s tests -v
"""
import os
import signal
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from wacli.cliente import FIN_ENTRADA, Cliente, LectorTerminal, construir_menu  # noqa: E402

SUELOS = ["casa", "suelo_clase", "suelo_linea"]          # se puede cambiar en un test (calibrar)


class Proc:
    """Proceso de mentira: sigue en marcha hasta recibir una señal o acabar() ."""
    def __init__(self, cmd, interactivo):
        self.cmd, self.interactivo = cmd, interactivo
        self.codigo = None
        self.senales = []

    def poll(self):
        return self.codigo

    def send_signal(self, sig):
        self.senales.append(sig)
        self.codigo = -int(sig)

    def wait(self, timeout=None):
        return self.codigo

    def kill(self):
        self.codigo = -9

    def acabar(self, codigo=0):
        self.codigo = codigo


class LedsFalsos:
    def __init__(self):
        self.llamadas = []
        self.cerrados = False

    def __getattr__(self, nombre):
        if nombre.startswith("aviso_") or nombre == "latido":
            return lambda *a: self.llamadas.append(nombre)
        raise AttributeError(nombre)

    def close(self):
        self.cerrados = True

    def off(self):
        pass


PERFILES = {
    "sigue_lineas": {"parametros": {"--vel": "curvas", "--kp": "Kp"},
                     "perfiles": {"1-lento": {"desc": "lento", "args": {"--vel": 60, "--kp": 70}},
                                  "2-normal": {"desc": "normal", "args": {"--vel": 100, "--kp": 90}}}},
    "tesoro": {"parametros": {"--vel": "recta", "--espera": "espera"},
               "perfiles": {"1-lento": {"desc": "lento", "args": {"--vel": 120, "--espera": 2.0}},
                            "2-normal": {"desc": "normal", "args": {"--vel": 200, "--espera": 2.0}}}},
}


class Base(unittest.TestCase):
    def setUp(self):
        import copy
        self.suelos = list(SUELOS)
        self.perfiles = copy.deepcopy(PERFILES)
        self.guardados = []
        menu, por_boton = construir_menu("python3", "/s", lambda: list(self.suelos),
                                         lambda: copy.deepcopy(self.perfiles), self._guardar_perfiles)
        self.lineas = []
        self.procs = []
        self.textos = []
        self.paradas_motor = 0
        self.leds = LedsFalsos()
        self.leds_abiertos = []

        def lanzar(cmd, interactivo):
            p = Proc(cmd, interactivo)
            self.procs.append(p)
            return p

        def abrir():
            nuevos = LedsFalsos()
            self.leds_abiertos.append(nuevos)
            return nuevos

        def parar():
            self.paradas_motor += 1

        self.cli = Cliente(menu, por_boton, lambda t: self.lineas.pop(0) if self.lineas else None,
                           lanzar, leds=self.leds, abrir_leds=abrir, parar_motores=parar,
                           salida=lambda *a, **k: self.textos.append(" ".join(str(x) for x in a)))
        self.cli.cfg["suelo"] = "casa"

    def _guardar_perfiles(self, datos):
        self.perfiles = datos
        self.guardados.append(datos)

    def escribir(self, *lineas):
        for linea in lineas:
            self.lineas.append(linea)
            self.cli.paso(0)

    def pulsar(self, n):
        self.cli.boton(n)
        self.cli.paso(0)

    def texto(self):
        return "\n".join(self.textos)

    def sigue_armado(self, perfil="2"):
        """Botón 1 -> perfil -> suelo (Enter = casa) -> ARMADO."""
        self.pulsar(1)
        self.escribir(perfil, "")
        self.assertIsNotNone(self.cli.armado)

    def tesoro_armado(self, perfil="2", suelo="", casa="2", tesoro="150 165"):
        self.pulsar(2)
        self.escribir(perfil, suelo, casa, tesoro)
        self.assertIsNotNone(self.cli.armado)


class TestMenu(Base):
    def test_entrar_y_volver_de_un_submenu(self):
        self.escribir("4")
        self.assertEqual(self.cli.pila[-1].titulo, "Calibración")
        self.escribir("0")
        self.assertEqual(len(self.cli.pila), 1)
        self.escribir("0")
        self.assertTrue(self.cli.terminado)

    def test_opcion_invalida(self):
        self.escribir("x")
        self.assertIn("no válida", self.texto())
        self.assertFalse(self.cli.terminado)


class TestArmada(Base):
    def test_orden_perfil_suelo_y_destello_por_dato(self):
        self.pulsar(1)
        self.assertIn("1. 1-lento", self.texto())                  # primero el PERFIL, con su detalle
        self.assertIn("vel 60 kp 70", self.texto())
        self.escribir("1")
        self.assertIn("1. casa   2. suelo_clase   3. suelo_linea", self.texto())   # luego el SUELO
        self.escribir("")
        self.assertEqual(self.leds.llamadas.count("aviso_dato"), 2)
        self.assertEqual(self.leds.llamadas[-1], "aviso_armado")   # pum, pum, pum
        self.assertEqual(self.procs, [])                            # armado, NO sale

    def test_la_terminal_no_da_la_salida(self):
        self.sigue_armado()
        self.escribir("", "1", "s")
        self.assertEqual(self.procs, [])
        self.assertIn("sólo se da con SW1 o SW2", self.texto())

    def test_sw1_y_sw2_dan_la_salida_al_instante(self):
        for boton in (1, 2):
            self.sigue_armado()
            self.leds.llamadas.clear()
            self.pulsar(boton)
            self.assertIsNone(self.cli.armado)
            cmd = self.procs[-1].cmd
            self.assertTrue(cmd[2].endswith("sigue_lineas.py"))     # el ARMADO, no el del botón
            self.assertEqual(cmd[3:], ["--suelo", "casa", "--vel", "100", "--kp", "90"])
            self.assertNotIn("aviso_movimiento", self.leds.llamadas)  # sin animación previa
            self.procs[-1].acabar(0)
            self.cli.paso(0)

    def test_sw3_desarma(self):
        self.tesoro_armado()
        self.pulsar(3)
        self.assertIsNone(self.cli.armado)
        self.assertEqual(self.procs, [])
        self.assertIn("desarmado", self.texto())
        self.pulsar(1)                                              # vuelve a funcionar el menú
        self.assertIsNotNone(self.cli.pregunta)

    def test_sw3_para_lo_que_ha_salido(self):
        self.sigue_armado()
        self.pulsar(1)
        self.pulsar(3)
        self.assertEqual(self.procs[0].senales[0], signal.SIGINT)   # como Ctrl+C
        self.assertIsNone(self.cli.proceso)
        self.assertEqual(self.paradas_motor, 1)                     # red de seguridad
        self.assertIn("aviso_parada", self.leds.llamadas)
        self.assertEqual(len(self.cli.pila), 1)

    def test_otro_boton_con_algo_en_marcha_no_lanza_nada(self):
        self.sigue_armado()
        self.pulsar(1)
        self.pulsar(2)
        self.assertEqual(len(self.procs), 1)
        self.assertIn("ya hay algo en marcha", self.texto())

    def test_tesoro_perfil_suelo_casa_tesoro(self):
        self.pulsar(2)
        self.escribir("2", "2")                                     # perfil normal, suelo_clase
        self.escribir("5")                                          # casa no válida
        self.assertIn("No vale", self.texto())
        self.escribir("2", "150 165")
        self.assertEqual(self.procs, [])
        self.pulsar(2)
        cmd = self.procs[0].cmd
        self.assertEqual(cmd[3:], ["normativa", "2", "suelo_clase", "150", "165", "--vel", "200", "--espera", "2",
                                   "--arranque", "ya"])
        self.assertEqual(self.cli.cfg["perfil_tesoro"], "2-normal")
        # la segunda vez, Enter repite todo lo anterior
        self.procs[0].acabar()
        self.cli.paso(0)
        self.pulsar(2)
        self.escribir("", "", "", "")
        self.pulsar(1)
        self.assertEqual(self.procs[1].cmd[3:], cmd[3:])

    def test_perfil_que_no_esta_no_vale(self):
        self.pulsar(2)
        self.escribir("7")
        self.assertIn("no está en la lista", self.texto())
        self.escribir("1-lento")                                    # por nombre
        self.assertEqual(self.cli.pregunta[2], 1)                   # ya pregunta el suelo

    def test_boton3_cancela_una_pregunta(self):
        self.pulsar(2)
        self.pulsar(3)
        self.assertIsNone(self.cli.pregunta)
        self.assertEqual(self.procs, [])
        self.assertIn("cancelado", self.texto())

    def test_tesoro_suelta_los_leds_y_los_recupera(self):
        self.tesoro_armado()
        self.pulsar(1)
        self.assertTrue(self.leds.cerrados)                          # el tesoro usa los LEDs
        self.assertIsNone(self.cli.leds)
        self.procs[0].acabar(0)
        self.cli.paso(0)
        self.assertEqual(len(self.leds_abiertos), 1)
        self.assertIs(self.cli.leds, self.leds_abiertos[0])
        self.assertIn("aviso_fin", self.cli.leds.llamadas)
        self.assertIn("terminado", self.texto())

    def test_tesoro_libre_perfil_primero_y_lo_escrito_manda(self):
        self.escribir("3", "1", "3", "--arena 187,187 --suelo casa --vel 90 --tesoro 121,99")
        self.pulsar(2)
        self.assertEqual(self.procs[0].cmd[3:], ["libre", "--vel", "120", "--espera", "2", "--arena", "187,187",
                                                  "--vel", "90", "--tesoro", "121,99", "--suelo", "suelo_linea",
                                                  "--arranque", "ya"])


class TestProcesos(Base):
    def test_programas_interactivos_heredan_la_terminal(self):
        self.escribir("4", "3")                                     # calibrar CNY
        self.assertTrue(self.procs[0].interactivo)
        self.assertIn("aviso_inicio", self.leds.llamadas)           # no mueve
        self.procs[0].acabar(0)
        self.cli.paso(0)
        self.escribir("1")                                          # calibrar giros: pregunta el suelo
        self.escribir("pista")                                      # un suelo NUEVO
        self.assertEqual(self.procs[1].cmd[-2:], ["--suelo", "pista"])
        self.assertIn("aviso_movimiento", self.leds.llamadas)
        self.assertIsNone(self.cli.armado)                          # las calibraciones no se arman

    def test_calibrar_distancia_solo_suelos_existentes(self):
        self.escribir("4", "2", "pista")
        self.assertIn("no está en la lista", self.texto())
        self.escribir("3")
        self.assertTrue(self.procs[0].cmd[2].endswith("calibrar_distancia.py"))
        self.assertEqual(self.procs[0].cmd[-2:], ["--suelo", "suelo_linea"])
        self.assertTrue(self.procs[0].interactivo)

    def test_pilas_nuevas_y_prueba_de_pilas_usan_el_suelo(self):
        self.escribir("4", "5", "2")
        self.assertEqual(self.procs[0].cmd[3:], ["--referencia", "--suelo", "suelo_clase"])
        self.procs[0].acabar(0)
        self.cli.paso(0)
        self.escribir("0", "5", "3", "")                            # Enter = el suelo de antes
        self.assertEqual(self.procs[1].cmd[3:], ["--suelo", "suelo_clase"])

    def test_proceso_que_acaba_solo(self):
        self.escribir("5", "5")                                     # sharp parado
        self.procs[0].acabar(1)
        self.cli.paso(0)
        self.assertIsNone(self.cli.proceso)
        self.assertIn("código 1", self.texto())
        self.assertEqual(self.cli.pila[-1].titulo, "Pruebas y sensores")

    def test_suelo_recien_calibrado_aparece_sin_reiniciar(self):
        self.escribir("4", "1", "pista")                            # calibra un suelo nuevo
        self.suelos.append("pista")                                 # calibrar_giro.py lo añade al json
        self.procs[0].acabar(0)
        self.cli.paso(0)
        self.escribir("0")
        self.pulsar(2)
        self.escribir("1")
        self.assertIn("4. pista", self.texto())
        self.escribir("", "1", "121 99")                            # Enter = el último (pista)
        self.pulsar(1)
        self.assertEqual(self.procs[1].cmd[5], "pista")

    def test_tesoro_siempre_arranca_ya_aunque_los_extra_pidan_boton(self):
        self.escribir("6", "3", "--arranque boton --pin-boton 24")
        self.escribir("0")
        self.tesoro_armado()
        self.pulsar(1)
        self.assertEqual(self.procs[0].cmd[-2:], ["--arranque", "ya"])   # el último manda (argparse)

    def test_editar_perfil_se_usa_al_instante(self):
        self.escribir("6", "2", "2", "--vel", "230")
        self.assertEqual(self.perfiles["tesoro"]["perfiles"]["2-normal"]["args"]["--vel"], 230.0)
        self.assertIn("200 -> 230", self.texto())
        self.escribir("0")
        self.tesoro_armado()
        self.pulsar(1)
        self.assertIn("230", self.procs[0].cmd)


class TestEntrada(Base):
    def test_fin_de_la_entrada_armado_no_sale(self):
        self.sigue_armado()
        self.escribir(FIN_ENTRADA)
        self.assertEqual(self.procs, [])

    def test_fin_de_la_entrada_en_una_pregunta_sale_sin_bucle(self):
        self.pulsar(2)
        self.escribir(FIN_ENTRADA)
        self.assertIsNone(self.cli.pregunta)
        self.assertTrue(self.cli.terminado)
        self.assertEqual(self.procs, [])
        self.assertEqual(self.texto().count("No vale"), 0)


@unittest.skipIf(os.name == "nt", "select() sobre pipes sólo funciona en Linux (la Raspberry)")
class TestLectorTerminal(unittest.TestCase):
    def test_varias_lineas_de_golpe_no_se_pierden(self):
        r, w = os.pipe()
        os.write(w, b"5\n8\n")
        leer = LectorTerminal(r)
        self.assertEqual(leer(0.1), "5")
        self.assertEqual(leer(0.1), "8")              # antes se quedaba escondida en el búfer
        self.assertIsNone(leer(0.05))
        os.write(w, b"0\n")
        os.close(w)
        self.assertEqual(leer(0.1), "0")
        self.assertEqual(leer(0.1), FIN_ENTRADA)       # una sola vez
        self.assertIsNone(leer(0.1))
        os.close(r)


if __name__ == "__main__":
    unittest.main()
