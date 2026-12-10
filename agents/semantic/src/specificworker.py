#!/usr/bin/python3
# -*- coding: utf-8 -*-
#
#    Copyright (C) 2026 by YOUR NAME HERE
#
#    This file is part of RoboComp
#
#    RoboComp is free software: you can redistribute it and/or modify
#    it under the terms of the GNU General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    RoboComp is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU General Public License for more details.
#
#    You should have received a copy of the GNU General Public License
#    along with RoboComp.  If not, see <http://www.gnu.org/licenses/>.
#

from pathlib import Path
import threading
import time
import sys

from PySide6 import QtCore
from PySide6.QtCore import QTimer, Signal, Qt
from PySide6.QtWidgets import QApplication
from pydsr import signals, Attribute, Node, Edge
from rich.console import Console
from genericworker import *
import interfaces as ifaces



sys.path.append('/opt/robocomp/lib')
console = Console(highlight=False)

import json
import subprocess

# Ruta a 'agents' para alcanzar el paquete compartido agent_generation (plantillas y generacion de
# agentes): el agente del concepto confirmado se genera y se lanza desde aqui.
AGENTS_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
# Datos de cada flujo fuera del agente generado (generate_agent hace rmtree): data/flows/<fecha_hora>_<caso>/
FLOWS_ROOT = os.path.join(os.path.dirname(AGENTS_ROOT), "data", "flows")
if AGENTS_ROOT not in sys.path:
    sys.path.insert(0, AGENTS_ROOT)
from agent_generation.agent_generator import generate_agent

from src.ontology_mapping import DSRSemanticWrapper, UNEXPLAINED_INTENTION_NAME, FOLLOW_AFFORDANCE_NAME
from src.episode_memory_reader import episode_from_memory, recording_to_explain
from src.case_rdf import decision_graph, is_v2, simulation_graph
from src.episode_contrast import DEFAULT_TBOX
from src.episode_rdf import graph_iri
from src.graphdb_client import GraphDBClient, GraphDBConfig
from src.graphdb_writer import GraphDBWriter
from src.hypothesis_config import HypothesisGeneratorConfig
from src.hypothesis_context import build_hypothesis_generation_context, compact_timestamp_token
from src.hypothesis_generator import ARM, GenerationResult, batch_timings, generate_from_memory, ollama_chat
from src.hypothesis_pipeline import error_batch
from src.hypothesis_service import SemanticHypothesisService
from src.live_causal_validator import LiveCausalValidator
from src.semantic_memory import SemanticMemoryError, case_graph, snapshot_from_dataset
from src.verdict_ingestor import ingest_verdict, load_verdict, mechanism_graph, summary_graph, verification_graph

# DSR contract with the inner simulator (attributes of the intention node)
HYPOTHESES_FILEPATH_ATTR = "hypotheses_filepath"
VERDICT_FILEPATH_ATTR = "verdict_filepath"
# Puesto por inner cuando agota su espera sin lote: el caso se cierra sin simular.
SEARCH_ABANDONED_ATTR = "search_abandoned"
# Mision que atiende la afordance del concepto: mission_controller crea una por afordance.
CONCEPT_AFFORDANCE_MISSION = "take_photos"



#: DSR updates that carry no fact of the semantic mirror: sensor streams, base setpoints, and the
#: pose attributes of RT edges (the mirror only reads whether robot->bottle exists). With the UEx
#: stack of 08/10 they arrive at ~350/s; handling and printing each one made the agent react to a
#: lost bottle 5 s late (docs_output/resultados/27).
NON_SEMANTIC_NODE_TYPES = frozenset({"imu"})
NON_SEMANTIC_ATTRIBUTES = frozenset({"imu_accelerometer", "imu_gyroscope", "imu_magnetic_fields",
                                     "imu_orientation", "robot_ref_adv_speed", "robot_ref_rot_speed"})

#: How long the generation waits for GraphDB to store the case and give it back. A healthy GraphDB
#: answers in milliseconds; past this the batch goes out empty (the simulator waits 180 s for it).
MEMORY_READ_TIMEOUT_S = 30.0


def write_consolidation_timing(path: Path, timing: dict, status: str) -> None:
    """The consolidation's own record, next to the batch: when GraphDB took the case's verdict and was done
    with it (epoch seconds), how long that took and how long since the change was found unexplained. It runs on
    the writer's thread, after the case's last write; failing to write it does not undo or repeat that write."""
    done_at = time.time()
    timing.update(status=status, finished_at=round(done_at, 3))
    if status == "written":
        timing["graphdb_s"] = round(done_at - timing["graphdb_started_at"], 3)
        timing["total_s"] = round(done_at - timing["unexplained_at"], 3) if timing.get("unexplained_at") else None
    try:
        path.write_text(json.dumps(timing, indent=1) + "\n", encoding="utf-8")
    except OSError as exc:
        console.print(f"Could not write the consolidation's timing to '{path}': {exc}", style="yellow")


class SpecificWorker(GenericWorker):
    # Class-level Qt signal: emitted from any thread (DSR slots may not run on the
    # main Qt thread). The QueuedConnection delivers it to _arm_sync_timer on the
    # main thread, where touching QTimer is safe.
    _sync_request = Signal()

    def __init__(self, proxy_map, configData, startup_check=False):
        super(SpecificWorker, self).__init__(proxy_map, configData)
        self.Period = configData["Period"]["Compute"]
        # Config con el que se lanza el agente del concepto generado: etc/config (real) o etc/config_sim
        self.concept_agent_config = str(configData.get("ConceptAgent", {}).get("Config", "etc/config")).strip('"')
        # Two DSR graphs, as the inner simulator: the working memory and the episodic one, where
        # the "Follow Person" mission publishes the path of its recording. With a single graph in
        # the config, there is no episodic one and the generation v2 cannot find the episode.
        self.g = self.graphs.get("work", self.g)
        self.episodic_g = self.graphs.get("episodic")

        # Coalescing infrastructure. Initialized first because everything below may
        # mutate semantic state, and from this point on slots could (in principle)
        # observe a partially-built worker.
        self._sync_lock = threading.Lock()
        self._bottle_id = None          # cached id of the 'bottle' node (see _bottle_node_id)
        self._sync_needed = False
        self._sync_pending = False
        self._sync_timer = QTimer()
        self._sync_timer.setSingleShot(True)
        self._sync_timer.setInterval(50)
        self._sync_timer.timeout.connect(self._drain_sync)
        self._sync_request.connect(self._arm_sync_timer, Qt.QueuedConnection)

        ##
        self.mapper = DSRSemanticWrapper()
        self.graphdb_config = GraphDBConfig.from_config(configData)
        self.graphdb_client = GraphDBClient(self.graphdb_config) if self.graphdb_config.enabled else None
        self.last_signature = None
        self.last_triples = set()
        self._last_validated_signature = None
        self.causal_validator = LiveCausalValidator()
        self.unexplained = False
        self.unexplained_reason = ""
        # When the live validator found the change unexplained (epoch seconds), for the case's timings.
        self.unexplained_at = None
        self.stop_inserted = False
        self.bootstrap_sync = True
        self.trigger_added: frozenset[tuple[str, str, str]] = frozenset()
        self.trigger_removed: frozenset[tuple[str, str, str]] = frozenset()
        self.hypothesis_generation_done = False
        self.last_hypotheses_path = None
        self.hypotheses_path_published = False
        self.ingested_verdict_paths: set[str] = set()
        self._parsed_ingestions = {}
        self.component_root = Path(__file__).resolve().parent.parent
        self.hypothesis_config = HypothesisGeneratorConfig.from_config(configData, self.component_root)
        enabled = self.hypothesis_config.enabled
        v2 = self.hypothesis_config.generation == "v2"
        self.hypothesis_service = (
            SemanticHypothesisService(self.hypothesis_config, log_hook=self._log_hypothesis_event)
            if enabled and not v2
            else None
        )
        # Generation v2: the LLM, and the batch of the case being explained (to consolidate the
        # verified mechanism and to recognise the verdict that answers it).
        self.llm = (
            ollama_chat(self.hypothesis_config.primary_model, self.hypothesis_config.ollama_base_url,
                        self.hypothesis_config.request_timeout_seconds,
                        self.hypothesis_config.think, self.hypothesis_config.num_ctx)
            if enabled and v2
            else None
        )
        self.current_batch = None
        self.current_episode = None
        self._waiting_for_recording = False
        self._foreign_verdict_paths: set[str] = set()
        self._ontology_loaded = False

        self.mapper.initialize_from_dsr(self.g)
        self._bootstrap_remote_state()
        # Every GraphDB write goes through its own thread: the loop, and the robot's stop, never wait for it.
        self.graphdb_writer = (
            GraphDBWriter(self.graphdb_client, lambda message, style: console.print(message, style=style),
                          mirror=self.last_triples)
            if self.graphdb_client is not None
            else None
        )
        self._load_ontology()
        ##

        try:
            # pydsr routes a callback by the annotations of its parameters, not by the signal named
            # here: every connected slot must be annotated exactly as its signal (an unannotated
            # `attribute_names` made update_node_att a node-deletion handler, called with the id
            # only). The attribute signals stay off, as they were in effect: the mirror follows
            # node and edge updates, and robot or IMU attributes change tens of times per second.
            # signals.connect(self.g, signals.UPDATE_NODE_ATTR, self.update_node_att)
            signals.connect(self.g, signals.UPDATE_NODE, self.update_node)
            signals.connect(self.g, signals.DELETE_NODE, self.delete_node)
            signals.connect(self.g, signals.UPDATE_EDGE, self.update_edge)
            # signals.connect(self.g, signals.UPDATE_EDGE_ATTR, self.update_edge_att)
            signals.connect(self.g, signals.DELETE_EDGE, self.delete_edge)
            console.print("signals connected")
        except Exception as e:
            console.print(f"Failed to connect DSR signals: {e}. Aborting startup.", style="red")
            raise
    
        if startup_check:
            self.startup_check()
        else:


            self.sync_semantic_to_graphdb()

            # for n in self.g.nodes():
            #     print(n)
            #     for e in self.g.edges(n):
            #         print("  ", e)
            self.print_graph()

            self.timer.timeout.connect(self.compute)
            self.timer.start(self.Period)
        


            # self._sync_semantic_graph(force=True)


    def __del__(self):
        """Destructor"""


    @QtCore.Slot()
    def compute(self):
        # Keep the robot stopped for the whole unexplained cycle: the change interrupts the
        # follow mission, and starting any other mission re-enables follow_me.
        if self.unexplained:
            self.deactivate_follow_affordance()

        if self.unexplained and not self.stop_inserted:
            inserted = self.insert_intention_hanging_for_robot()
            if inserted:
                self.stop_inserted = True
                console.print(
                    f"Unexplained change detected. Intention node inserted. Reason: {self.unexplained_reason}",
                    style="red",
                )
            else:
                console.print(
                    f"Unexplained change detected, but intention node could not be inserted. Reason: {self.unexplained_reason}",
                    style="red",
                )

        if self.unexplained and self._case_abandoned():
            return True

        if self.unexplained and self.hypothesis_config.enabled and not self.hypothesis_generation_done:
            self.generate_hypotheses_json()
            # La llamada al LLM bloquea el ciclo: inner puede haber abandonado mientras tanto.
            if self._case_abandoned():
                return True

        # Publish (and retry until the node accepts it) the hypotheses batch path so
        # the inner simulator can pick it up from the working memory.
        if (
            self.unexplained
            and self.hypothesis_generation_done
            and self.last_hypotheses_path is not None
            and not self.hypotheses_path_published
        ):
            self.hypotheses_path_published = self._publish_path_attribute(
                HYPOTHESES_FILEPATH_ATTR, self.last_hypotheses_path
            )

        # Once the hypotheses are out, watch for the inner simulator's verdict and
        # close the loop: consolidate the accepted causal relation and resolve the
        # unexplained intention.
        if self.unexplained and self.hypotheses_path_published:
            self._check_and_ingest_verdict()

        return True


    def startup_check(self):
        QTimer.singleShot(200, QApplication.instance().quit)

    def _log_hypothesis_event(self, level: str, message: str) -> None:
        styles = {
            "info": "cyan",
            "warning": "yellow",
            "error": "red",
        }
        console.print(message, style=styles.get(level, "white"))

    def _publish_path_attribute(self, attribute_name: str, path) -> bool:
        """Expose a file path as an attribute of the 'unexplained' intention node so
        other agents (inner_simulator) can pick it up from the working memory."""
        node = self.g.get_node(UNEXPLAINED_INTENTION_NAME)
        if node is None:
            console.print(
                f"Cannot publish {attribute_name}: '{UNEXPLAINED_INTENTION_NAME}' node not found yet.",
                style="yellow",
            )
            return False
        try:
            node.attrs[attribute_name] = Attribute(str(path), self.agent_id)
            self.g.update_node(node)
        except Exception as exc:
            console.print(f"Cannot publish {attribute_name} on intention node: {exc}", style="red")
            return False
        console.print(f"Published {attribute_name}='{path}' on intention node.", style="cyan")
        return True

    def _check_and_ingest_verdict(self) -> None:
        """Ingest the verdict published by the inner simulator on the intention node:
        write the episodic explanation to GraphDB and resolve the unexplained cycle."""
        node = self.g.get_node(UNEXPLAINED_INTENTION_NAME)
        if node is None or VERDICT_FILEPATH_ATTR not in node.attrs:
            return
        verdict_path = str(node.attrs[VERDICT_FILEPATH_ATTR].value)
        if not verdict_path or verdict_path in self.ingested_verdict_paths:
            return

        ingestion = self._parsed_ingestions.get(verdict_path)
        if ingestion is None:
            ingestion = ingest_verdict(verdict_path)
            self._parsed_ingestions[verdict_path] = ingestion
        if not ingestion.ok:
            self.ingested_verdict_paths.add(verdict_path)
            console.print(f"Verdict at '{verdict_path}' could not be ingested: {ingestion.reason}", style="red")
            return

        # Generation v2: only the verdict on our own batch answers the case. The simulator may first
        # simulate its static causes, if it finds the recording before the batch is out.
        if self.current_batch is not None and ingestion.case_id != self.current_batch.get("case_id"):
            if verdict_path not in self._foreign_verdict_paths:
                self._foreign_verdict_paths.add(verdict_path)
                console.print(
                    f"Verdict for case '{ingestion.case_id}' does not answer batch "
                    f"'{self.current_batch.get('case_id')}': waiting for its own.",
                    style="yellow",
                )
            return

        # The simulation results and supported explanation go next to the decisions, in the case's
        # graph, with the legacy consolidation triples (contracts 1.12), whose explanation links its
        # simulation (contracts 1.15). Selecting an explanation does not assert a physical cause
        # (contracts 1.11). What the verification knows, accepted or not, goes with them (contracts 1.13).
        seen_at = time.time()
        runs = mechanism = verification = None
        v2 = is_v2(self.current_batch)
        if v2:
            verdict = load_verdict(verdict_path)
            if verdict is not None:
                runs = simulation_graph(self.current_batch, verdict, verdict_path)
                verification = verification_graph(self.current_batch, verdict, self.current_episode)
            if ingestion.triples:
                mechanism = mechanism_graph(self.current_batch, ingestion.accepted_hypothesis_id, self.current_episode)
        if self.graphdb_writer is not None and (ingestion.triples or runs is not None):
            triples = set(ingestion.triples)
            legacy = (summary_graph(self.current_batch, ingestion.accepted_intervention, ingestion.accepted_hypothesis_id)
                      if v2 and triples else None)
            pieces = {"summary": legacy, "runs": runs, "explanation": mechanism, "verification": verification}
            payloads = [graph.serialize(format="turtle") for graph in pieces.values() if graph is not None]
            episode_iri = str(graph_iri(self.current_batch["episode"]["id"])) if v2 else None
            # How long the consolidation took, for the cost of the case (docs_output/diseno/evaluacion.md, 4.3).
            timing = {"case_id": ingestion.case_id, "verdict_path": verdict_path,
                      "batch_path": str(self.last_hypotheses_path) if self.last_hypotheses_path else None,
                      "unexplained_at": None if self.unexplained_at is None else round(self.unexplained_at, 3),
                      "verdict_seen_at": round(seen_at, 3),
                      "graphs_built_s": round(time.time() - seen_at, 3),
                      "triples": {name: len(graph) for name, graph in pieces.items() if graph is not None},
                      "queued_at": round(time.time(), 3)}
            if not v2 and triples:
                timing["triples"]["live"] = len(triples)
            timing_path = self.hypothesis_config.output_dir / f"{ingestion.case_id}_consolidation.json"

            def consolidate(client):
                timing.setdefault("graphdb_started_at", round(time.time(), 3))
                timing["attempts"] = timing.get("attempts", 0) + 1
                if not v2 and triples:      # generation v1 has no case graph: the live graph, as before
                    client.apply_delta(added=triples, removed=set())
                for payload in payloads:
                    client.add_to_graph(payload, episode_iri)
                write_consolidation_timing(timing_path, timing, "written")
            self.graphdb_writer.submit(f"consolidate the verdict of case '{ingestion.case_id}'", consolidate,
                                       on_failure=lambda: write_consolidation_timing(timing_path, timing, "failed"))
        if runs is not None:
            console.print(f"Simulation runs of case '{ingestion.case_id}' in the episode graph "
                          f"({len(runs)} triples).", style="cyan")

        if ingestion.triples:
            console.print(
                f"Case '{ingestion.case_id}' explained by intervention "
                f"'{ingestion.accepted_intervention}' ({len(ingestion.triples)} triples).",
                style="green",
            )
            if mechanism is not None:
                accepted = next(h for h in self.current_batch["hypotheses"]
                                if h["hypothesis_id"] == ingestion.accepted_hypothesis_id)
                console.print(
                    f"Simulation-supported explanation '{accepted['mechanism']}': {accepted['title']} "
                    f"({len(mechanism)} triples in the episode graph).",
                    style="green",
                )
        else:
            console.print(
                f"Verdict for case '{ingestion.case_id}' accepted no hypothesis: {ingestion.reason}",
                style="yellow",
            )

        self.ingested_verdict_paths.add(verdict_path)
        # Antes de cerrar el caso: mission_controller pasa a las fotos si el concepto ya existe
        # cuando desaparece el nodo del caso.
        self._create_concept_from_verdict(verdict_path)
        self._resolve_unexplained_cycle(node)

    def _case_abandoned(self) -> bool:
        """Si inner marco el caso como abandonado (agoto su espera sin lote), se cierra sin simular
        y se descarta el lote que llegue tarde."""
        node = self.g.get_node(UNEXPLAINED_INTENTION_NAME)
        if node is None or SEARCH_ABANDONED_ATTR not in node.attrs or not node.attrs[SEARCH_ABANDONED_ATTR].value:
            return False
        console.print("The inner simulator abandoned the case (no batch in time): closing it.", style="yellow")
        self._resolve_unexplained_cycle(node)
        return True

    def _close_case_without_batch(self, reason: str) -> None:
        """La generacion fallo sin publicar lote: se cierra el caso para que termine la busqueda."""
        console.print(f"No hypotheses batch ({reason}): closing the case.", style="red")
        self._resolve_unexplained_cycle(self.g.get_node(UNEXPLAINED_INTENTION_NAME))

    def _create_concept_from_verdict(self, verdict_path: str) -> None:
        """Concepto de la causa confirmada por el veredicto (aceptada, o provisional con
        AcceptMostProbable en inner): su nodo con la posicion y medidas de la mejor repeticion, su
        afordance photograph_me y su agente, generado desde las plantillas. Solo causas espaciales."""
        verdict = load_verdict(verdict_path)
        if verdict is None:
            return
        confirmed_id = verdict.get("accepted_hypothesis_id") or verdict.get("provisional_hypothesis_id")
        hypothesis = next((h for h in verdict.get("hypotheses", []) if h.get("hypothesis_id") == confirmed_id), None)
        if hypothesis is None:
            console.print("Verdict without a confirmed hypothesis: no concept is created.", style="yellow")
            return
        # El concepto se llama como la causa del catalogo (nodo y agente concept_<nombre>).
        concept = (hypothesis.get("cause") or {}).get("name")
        sample = (hypothesis.get("best_generated_instances") or {}).get("sample") or {}
        if concept is None or "x_m" not in sample:
            console.print(f"Confirmed hypothesis {confirmed_id} has no spatial concept: none is created.", style="yellow")
            return
        if self.g.get_node(concept) is not None:
            return

        robot_node = self.g.get_node("robot")
        concept_node = Node(agent_id=self.agent_id, type="object", name=concept)
        if robot_node is not None and "pos_x" in robot_node.attrs:
            concept_node.attrs["pos_x"] = Attribute(float(robot_node.attrs["pos_x"].value) - 200.0, self.agent_id)
            concept_node.attrs["pos_y"] = Attribute(float(robot_node.attrs["pos_y"].value), self.agent_id)
        # Metros de PyBullet, en el marco del mundo: lo que el agente del concepto lee como creencia.
        concept_node.attrs["simulated_position"] = Attribute([float(sample["x_m"]), float(sample["y_m"]), 0.0], self.agent_id)
        if "diameter_m" in sample:
            concept_node.attrs["concept_size"] = Attribute(
                [float(sample["diameter_m"]), float(sample["diameter_m"]), float(sample.get("height_m", 0.0))], self.agent_id)
        self.g.insert_node(concept_node)
        concept_node = self.g.get_node(concept)

        photograph_me_node = Node(agent_id=self.agent_id, type="affordance", name="photograph_me")
        if "pos_x" in concept_node.attrs:
            photograph_me_node.attrs["pos_x"] = Attribute(concept_node.attrs["pos_x"].value, self.agent_id)
            photograph_me_node.attrs["pos_y"] = Attribute(concept_node.attrs["pos_y"].value - 100.0, self.agent_id)
        photograph_me_node.attrs["parent"] = Attribute(concept_node.id, self.agent_id)
        photograph_me_node.attrs["aff_interacting"] = Attribute(False, self.agent_id)
        photograph_me_node.attrs["aff_mission"] = Attribute(CONCEPT_AFFORDANCE_MISSION, self.agent_id)
        self.g.insert_node(photograph_me_node)
        photograph_me_node = self.g.get_node("photograph_me")
        # Edge(destino, origen, ...): concepto -> photograph_me
        self.g.insert_or_assign_edge(Edge(photograph_me_node.id, concept_node.id, "has_intention", self.agent_id))
        console.print(f"Created '{concept}' + 'photograph_me' from {confirmed_id} "
                      f"({'accepted' if verdict.get('accepted_hypothesis_id') else 'provisional'}): {sample}.", style="bold green")

        if not self._launch_concept_agent(concept, verdict_path, verdict.get("case_id") or "", confirmed_id):
            console.print(f"concept_{concept} could not be generated/launched.", style="bold red")

    def _launch_concept_agent(self, concept: str, verdict_path: str = "", case_id: str = "",
                              hypothesis_id: str = "") -> bool:
        """Genera concept_<concepto> desde las plantillas y lo lanza. Su log, fotos, verificacion y modelo van a
        la carpeta del flujo (data/flows/<fecha_hora>_<caso>/), que no se borra al regenerar el agente."""
        agent_name = f"concept_{concept}"
        console.print(f"Generating {agent_name} from the templates...", style="bold yellow")
        if not generate_agent(concept, AGENTS_ROOT):
            return False
        agent_dir = os.path.join(AGENTS_ROOT, agent_name)
        flow_dir = os.path.join(FLOWS_ROOT, f"{time.strftime('%Y%m%d_%H%M%S')}_{case_id or concept}")
        os.makedirs(flow_dir, exist_ok=True)
        # Que caso, veredicto e hipotesis produjeron este flujo
        with open(os.path.join(flow_dir, "flow.json"), "w") as f:
            json.dump({"case_id": case_id, "concept": concept, "agent": agent_name, "hypothesis_id": hypothesis_id,
                       "verdict_path": verdict_path, "config": self.concept_agent_config,
                       "launched_at": time.strftime("%Y-%m-%d %H:%M:%S")}, f, indent=2)
        log_path = os.path.join(flow_dir, f"{agent_name}.log")
        # El agente lee la carpeta del flujo de INSIGHT_FLOW_DIR (sin ella, Photo_save_dir de su config)
        subprocess.Popen(["bin/" + agent_name, self.concept_agent_config], cwd=agent_dir,
                         stdout=open(log_path, "w"), stderr=subprocess.STDOUT,
                         env={**os.environ, "INSIGHT_FLOW_DIR": flow_dir})
        console.print(f"{agent_name} generated and launched from {agent_dir} with {self.concept_agent_config} (log: {log_path}).", style="bold green")
        return True

    def _resolve_unexplained_cycle(self, intention_node) -> None:
        """Remove the unexplained intention node and re-arm the detection cycle."""
        try:
            if intention_node is not None:
                self.g.delete_node(intention_node.id)
        except Exception as exc:
            console.print(f"Could not delete intention node: {exc}", style="red")
        self.unexplained = False
        self.unexplained_reason = ""
        self.unexplained_at = None
        self.stop_inserted = False
        self.hypothesis_generation_done = False
        self.last_hypotheses_path = None
        self.hypotheses_path_published = False
        self.trigger_added = frozenset()
        self.trigger_removed = frozenset()
        self.current_batch = None
        self.current_episode = None
        self._waiting_for_recording = False
        self._foreign_verdict_paths = set()
        console.print("Unexplained cycle resolved and re-armed.", style="green")

    def deactivate_follow_affordance(self) -> None:
        """Stop the robot by deactivating the follow affordance: concept_robot stops when
        it is not interacting, and mission_controller closes the follow mission."""
        follow_node = self.g.get_node(FOLLOW_AFFORDANCE_NAME)
        if follow_node is None or "aff_interacting" not in follow_node.attrs:
            return
        if follow_node.attrs["aff_interacting"].value:
            follow_node.attrs["aff_interacting"].value = False
            self.g.update_node(follow_node)
            console.print("Follow affordance deactivated: robot stopped.", style="red")

    def insert_intention_hanging_for_robot(self) -> bool:
        """Insert an unexplained intention node hanging from robot with a has_intention edge."""
        robot_node = self.g.get_node("robot")
        if robot_node is None:
            console.print("Cannot insert intention: robot node not found.", style="red")
            return False

        intention_node = Node(
            agent_id=self.agent_id,
            type="intention",
            name=UNEXPLAINED_INTENTION_NAME,
        )

        intention_id = self.g.insert_node(intention_node)
        if intention_id is None:
            existing = self.g.get_node(UNEXPLAINED_INTENTION_NAME)
            if existing is None:
                console.print("Cannot insert intention: node creation failed.", style="red")
                return False
            intention_node = existing
            intention_id = intention_node.id

        has_intention_edge = Edge(robot_node.id, intention_id, "has_intention", self.agent_id)
        edge_ok = self.g.insert_or_assign_edge(has_intention_edge)
        if not edge_ok:
            console.print("Cannot link robot to intention using has_intention edge.", style="red")
            return False

        return True

    def print_graph(self):
        """Print node names and outgoing edges for quick graph visualization."""
        try:
            nodes = self.g.get_nodes()
        except Exception as e:
            console.print(f"Could not read graph nodes: {e}", style="red")
            return

        console.print("=== DSR Graph ===", style="cyan")
        if not nodes:
            console.print("(empty graph)", style="yellow")
            return

        for node in nodes:
            node_id = getattr(node, "id", "?")
            node_name = getattr(node, "name", f"node_{node_id}")
            node_type = getattr(node, "type", "unknown")
            console.print(f"- {node_name} [{node_type}] id={node_id}", style="white")

            try:
                node_edges = node.get_edges()
            except Exception:
                node_edges = []

            outgoing = [e for e in node_edges if getattr(e, "origin", None) == node_id]
            if not outgoing:
                console.print("    -> (no outgoing edges)", style="dim")
                continue

            for edge in outgoing:
                dst_id = getattr(edge, "destination", None)
                dst_node = self.g.get_node(dst_id) if dst_id is not None else None
                dst_name = getattr(dst_node, "name", str(dst_id))
                edge_type = getattr(edge, "type", "unknown")
                console.print(f"    -> [{edge_type}] {dst_name}", style="green")


    # Semantic

    def _bootstrap_remote_state(self) -> None:
        if self.graphdb_client is None:
            return

        try:
            remote_triples = self.graphdb_client.get_graph_triples()
            managed_remote_triples = self.mapper.filter_managed_triples(remote_triples)
            self.last_triples = managed_remote_triples
            self.last_signature = tuple(sorted(managed_remote_triples))
            console.print(
                f"Bootstrap semantic snapshot loaded from GraphDB: "
                f"{len(managed_remote_triples)} managed triples.",
                style="cyan",
            )
        except Exception as e:
            console.print(
                f"Could not bootstrap semantic snapshot from GraphDB: {e}",
                style="yellow",
            )

    def _load_ontology(self) -> None:
        """Put the INSIGHT TBox in its own named graph of GraphDB: the schema of what the agent stores,
        and what the generation reads its vocabulary from. Replaced as a whole, so the store always
        holds the TBox in use. If GraphDB is not reachable, the next case tries again."""
        if self.graphdb_writer is None or self._ontology_loaded:
            return
        tbox = Path(DEFAULT_TBOX).read_text(encoding="utf-8")
        graph = self.graphdb_config.ontology_graph
        self._ontology_loaded = True          # queued; back to False if every attempt fails

        def load(client):
            client.replace_graph(tbox, graph)
            return f"INSIGHT TBox loaded into {graph}."

        def failed():
            self._ontology_loaded = False
        self.graphdb_writer.submit("load the INSIGHT TBox", load, on_failure=failed)

    def _arm_sync_timer(self) -> None:
        """Arm the coalescing timer. Runs on the main thread (QueuedConnection)."""
        if not self._sync_timer.isActive():
            self._sync_timer.start()

    def _request_sync(self) -> None:
        """Mark semantic state needed and request a coalesced sync. Thread-safe."""
        emit = False
        with self._sync_lock:
            self._sync_needed = True
            if not self._sync_pending:
                self._sync_pending = True
                emit = True
        if emit:
            self._sync_request.emit()

    def _drain_sync(self) -> None:
        """Coalesced sync entrypoint. Runs on the main thread when the QTimer fires."""
        with self._sync_lock:
            if not self._sync_needed:
                self._sync_pending = False
                return
            self._sync_needed = False

        self.sync_semantic_to_graphdb()

        rearm = False
        with self._sync_lock:
            if self._sync_needed:
                # A slot mutated state during the sync; arm another coalescing window.
                rearm = True
            else:
                self._sync_pending = False
        if rearm:
            self._sync_timer.start()

    def sync_semantic_to_graphdb(self):
        # Validate the change under the lock and queue it for GraphDB: this runs on the main
        # thread, the one that stops the robot, so it does not wait for GraphDB (graphdb_writer).
        with self._sync_lock:
            state = self.mapper.get_state()
            current_triples = set(state.triples)
            signature = state.signature
            removed_triples = self.last_triples - current_triples
            added_triples = current_triples - self.last_triples

            # Only validate when the semantic state has actually changed since the last
            # validation. last_signature tracks the last state queued for GraphDB, which starts
            # as what GraphDB held at start-up; _last_validated_signature, the last one validated.
            if signature != self._last_validated_signature:
                if self.bootstrap_sync:
                    console.print("Skipping causal validation during bootstrap synchronization.", style="yellow")
                else:
                    validation = self.causal_validator.validate_delta(
                        removed=removed_triples,
                        added=added_triples,
                        current=current_triples,
                    )
                    if validation.unexplained:
                        # Snapshot the triggering delta only on the False->True transition,
                        # so retries / unrelated later syncs don't overwrite the original cause.
                        if not self.unexplained:
                            self.trigger_added = frozenset(added_triples)
                            self.trigger_removed = frozenset(removed_triples)
                            self.unexplained_at = time.time()
                        self.unexplained = True
                        self.unexplained_reason = validation.reason
                        console.print(
                            f"[CausalValidator] unexplained=True for retract {validation.retract}. {validation.reason}",
                            style="red",
                        )
                        self.hypothesis_generation_done = False
                self._last_validated_signature = signature

            self.bootstrap_sync = False
            if signature == self.last_signature:
                return
            self.last_signature = signature
            self.last_triples = current_triples

        if self.graphdb_writer is None:
            console.print("GraphDB disabled. Semantic state updated locally.", style="yellow")
            return
        self.graphdb_writer.sync_mirror(current_triples)

    def generate_hypotheses_json(self) -> None:
        if self.hypothesis_config.generation == "v2":
            self._generate_from_episode()
            return
        if self.hypothesis_service is None:
            return

        current_triples = set(self.mapper.get_state().triples)
        graph_source = "graphdb_mirror" if self.graphdb_client is not None else "local_semantic_state"
        graph_endpoint = self.graphdb_config.statements_url if self.graphdb_client is not None else ""

        context = build_hypothesis_generation_context(
            dsr_graph=self.g,
            current_triples=current_triples,
            added_triples=self.trigger_added,
            removed_triples=self.trigger_removed,
            unexplained_reason=self.unexplained_reason,
            description_path=self.hypothesis_config.description_path,
            description_char_limit=self.hypothesis_config.description_char_limit,
            graph_source=graph_source,
            graph_endpoint=graph_endpoint,
        )
        console.print(
            f"[HypothesisService] Context built for case_id='{context.get('case_id', '')}' "
            f"with {len(context.get('current_triples', []))} current triples, "
            f"+{len(context.get('added_triples', []))} added, "
            f"-{len(context.get('removed_triples', []))} removed and "
            f"{len(context.get('dsr_nodes', []))} DSR nodes.",
            style="cyan",
        )

        self._restore_mirror()
        try:
            generation_started_at = time.perf_counter()
            result = self.hypothesis_service.generate(context)
            generation_elapsed = time.perf_counter() - generation_started_at
            self.hypothesis_generation_done = True
            if result.ok:
                self.last_hypotheses_path = result.output_path
                self.hypotheses_path_published = False
                console.print(
                    f"Hypothesis batch generated at {result.output_path}. "
                    f"{len(result.batch.get('hypotheses', []))} hypotheses exported. "
                    f"Elapsed: {generation_elapsed:.3f}s.",
                    style="cyan",
                )
            else:
                console.print(
                    f"Hypothesis batch generation failed. Error payload stored at {result.output_path}. "
                    f"Reason: {result.error}. Elapsed: {generation_elapsed:.3f}s.",
                    style="yellow",
                )
                self._close_case_without_batch(str(result.error))
        except Exception as exc:
            generation_elapsed = time.perf_counter() - generation_started_at
            self.hypothesis_generation_done = True
            console.print(
                f"Unexpected error during hypothesis generation: {exc}. "
                f"Elapsed: {generation_elapsed:.3f}s.",
                style="red",
            )
            self._close_case_without_batch(str(exc))

    def _generate_from_episode(self) -> None:
        """Generation v2 (contract 3): the episode from the recording of the episodic memory goes to the
        semantic memory (GraphDB), with the change the live validator found unexplained; the generation
        reads the case back from there (the TBox's graph and the case's) and runs the LLM in symbols,
        then coherence, contrast, grounding and budget (hypothesis_generator).

        The recording holds the fall and the reaction once the follow mission stops: wait for it as
        the inner simulator does (recording_to_explain). One attempt per unexplained change. A
        batch whose LLM attempts all failed is published too: it has no hypotheses, the simulator
        only runs the nominal, and the case stays unexplained. So is one when the semantic memory
        cannot store or give back the case: the LLM is not asked, and the episode's JSON is never read
        in its place (plan_memoria_semantica.md, change B).
        """
        nodes = self.episodic_g.get_nodes() if self.episodic_g is not None else []
        recording = recording_to_explain(nodes)
        if recording is None:
            if not self._waiting_for_recording:
                self._waiting_for_recording = True
                console.print(
                    "[Generation v2] Waiting for the recording of the follow mission in the episodic memory"
                    + ("." if self.episodic_g is not None else ": no episodic graph in the config!"),
                    style="yellow",
                )
            return
        self._waiting_for_recording = False
        self.hypothesis_generation_done = True
        # The instants and stages of the case, for the batch's timings (contracts 1.15).
        ready_at = time.time()
        stages = {} if self.unexplained_at is None else {"wait_for_recording": ready_at - self.unexplained_at}
        timings = {"unexplained_at": self.unexplained_at, "recording_ready_at": ready_at, "stages_s": stages}
        self._restore_mirror()
        config = self.hypothesis_config
        case_id = f"semantic_unexplained_{compact_timestamp_token()}"
        trigger = self._trigger_summary()
        started = time.perf_counter()
        try:
            episode = episode_from_memory(recording)
            config.output_dir.mkdir(parents=True, exist_ok=True)
            episode_path = config.output_dir / f"{case_id}_episode.json"
            episode_path.write_text(json.dumps(episode, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
        except Exception as exc:
            console.print(f"[Generation v2] No batch for '{recording}': {exc}", style="red")
            self._close_case_without_batch(str(exc))
            return
        stages["episode"] = time.perf_counter() - started
        clock = time.perf_counter()
        try:
            memory = self._store_and_read_case(case_id, episode, trigger)
            stages["semantic_memory"] = time.perf_counter() - clock
            result = generate_from_memory(
                memory, self.llm, model=config.primary_model, output_dir=config.output_dir, case_id=case_id,
                budget=config.budget, max_attempts=config.max_attempts, self_model_path=config.description_path,
                episode_path=str(episode_path), log=lambda message: console.print(f"[Generation v2] {message}", style="cyan"),
                timings=timings,
            )
        except (SemanticMemoryError, TimeoutError, OSError) as exc:
            console.print(f"[Generation v2] The semantic memory could not give case '{case_id}' back: {exc}. "
                          "The LLM is not asked; the batch goes out without hypotheses.", style="red")
            stages.setdefault("semantic_memory", time.perf_counter() - clock)
            result = self._memory_error_batch(case_id, episode, trigger, episode_path, exc, timings)
        except Exception as exc:
            console.print(f"[Generation v2] No batch for '{recording}': {exc}", style="red")
            self._close_case_without_batch(str(exc))
            return
        self.current_batch = result.batch
        self.current_episode = result.episode or episode
        self.last_hypotheses_path = result.batch_path
        self.hypotheses_path_published = False
        self._store_decisions(result.batch, self.current_episode, result.batch_path)
        to_simulate = sum(h["status"] == "to_simulate" for h in result.batch["hypotheses"])
        console.print(
            f"[Generation v2] Batch '{case_id}' ({result.batch['status']}) at {result.batch_path}: "
            f"{len(result.batch['hypotheses'])} hypotheses, {to_simulate} to simulate, "
            f"{result.batch['attempts']} LLM attempts. Elapsed: {time.perf_counter() - started:.3f}s.",
            style="cyan" if result.ok else "yellow",
        )

    def _restore_mirror(self) -> None:
        """A case starts with the live graph back to the mirror of the working memory alone. The graphs
        of previous cases stay: GraphDB is the semantic memory's long-term store (decision of 08/10),
        and each case is in its own graph, with the TBox, contracts and code it was written with."""
        if self.graphdb_writer is None:
            return
        self._load_ontology()
        with self._sync_lock:
            mirror = set(self.mapper.get_state().triples)
        self.graphdb_writer.restore_mirror(mirror)

    def _store_and_read_case(self, case_id: str, episode: dict, trigger: dict):
        """Write the case to its graph in GraphDB (the episode, the trigger and the provenance) and read
        it back with the TBox's graph: the snapshot the generation reads. Both go through the writer's
        queue, after every earlier write; the robot is already stopped."""
        if self.graphdb_writer is None:
            raise SemanticMemoryError("GraphDB is disabled in the config: there is no semantic memory to read from")
        graph, ontology = str(graph_iri(episode["episode_id"])), self.graphdb_config.ontology_graph
        turtle = case_graph(episode, trigger, case_id).serialize(format="turtle")

        def store_and_read(client):
            client.replace_graph(turtle, graph)
            return client.read_graphs([ontology, graph])
        dataset = self.graphdb_writer.call("store the case and read it back", store_and_read,
                                           timeout_s=MEMORY_READ_TIMEOUT_S)
        return snapshot_from_dataset(dataset, ontology, graph)

    def _memory_error_batch(self, case_id: str, episode: dict, trigger: dict, episode_path, error,
                            timings: dict | None = None) -> GenerationResult:
        """The batch published when the semantic memory could not give the case back: no hypotheses."""
        config = self.hypothesis_config
        batch = error_batch(episode, [f"semantic memory: {error}"], arm=ARM, budget=config.budget, attempts=0,
                            case_id=case_id, model=config.primary_model, trigger=trigger,
                            episode_path=str(episode_path))
        batch["timings"] = batch_timings(timings)
        batch_path = config.output_dir / f"{case_id}.json"
        batch_path.write_text(json.dumps(batch, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
        return GenerationResult(ok=False, batch=batch, batch_path=batch_path, prompt_path=None, transcript_path=None,
                                episode=episode)

    def _store_decisions(self, batch: dict, episode: dict, batch_path) -> None:
        """Keep what the memory decided about each hypothesis next to the episode (contracts 1.8)."""
        if self.graphdb_writer is None:
            return
        try:
            turtle = decision_graph(batch, episode, str(batch_path)).serialize(format="turtle")
        except Exception as exc:
            console.print(f"[Generation v2] Could not store the decisions in GraphDB: {exc}", style="yellow")
            return
        graph = str(graph_iri(episode["episode_id"]))
        self.graphdb_writer.submit("store the decisions", lambda client: client.add_to_graph(turtle, graph))

    def _trigger_summary(self) -> dict:
        def listed(triples):
            return [{"subject": s, "predicate": p, "object": o} for s, p, o in sorted(triples)]
        return {"unexplained_reason": self.unexplained_reason, "removed_triples": listed(self.trigger_removed),
                "added_triples": listed(self.trigger_added)}

    # =============== DSR SLOTS  ================
    # =============================================

    def update_node_att(self, id: int, attribute_names: [str]):
        if attribute_names and NON_SEMANTIC_ATTRIBUTES.issuperset(attribute_names):
            return
        node = self.g.get_node(id)
        node_type = getattr(node, "type", None) if node is not None else None
        with self._sync_lock:
            semantic_changed = self.mapper.updated_node(self.g, node_type)
        if semantic_changed:
            self._request_sync()
        # console.print(f"UPDATE NODE ATT: {id} {attribute_names}", style='green')

    def update_node(self, id: int, type: str):
        if type in NON_SEMANTIC_NODE_TYPES:
            return
        if type == "bottle":
            self._bottle_id = id
        with self._sync_lock:
            semantic_changed = self.mapper.updated_node(self.g, type)
        if semantic_changed:
            self._request_sync()

        # console.print(f"UPDATE NODE: {id} {type}", style='green')

    def delete_node(self, id: int):
        self._bottle_id = None
        with self._sync_lock:
            self.mapper.initialize_from_dsr(self.g)
        self._request_sync()

        # console.print(f"DELETE NODE:: {id} ", style='green')

    def update_edge(self, fr: int, to: int, type: str):
        # Of the RT edges, only robot->bottle changes the mirror (by existing or not); the rest are
        # re-assigned every cycle with new poses.
        if type == "RT" and to != self._bottle_node_id():
            return
        with self._sync_lock:
            semantic_changed = self.mapper.updated_edge(self.g, type)
        if semantic_changed:
            self._request_sync()

        # console.print(f"UPDATE EDGE: {fr} to {type}", type, style='green')

    def update_edge_att(self, fr: int, to: int, type: str, attribute_names: [str]):
        if type == "RT":           # a pose is not a semantic fact; the edge's existence is (update/delete_edge)
            return
        with self._sync_lock:
            semantic_changed = self.mapper.updated_edge(self.g, type)
        if semantic_changed:
            self._request_sync()
        # console.print(f"UPDATE EDGE ATT: {fr} to {type} {attribute_names}", style='green')

    def _bottle_node_id(self):
        if self._bottle_id is None:
            node = self.g.get_node("bottle")
            self._bottle_id = node.id if node is not None else None
        return self._bottle_id

    def delete_edge(self, fr: int, to: int, type: str):
        with self._sync_lock:
            semantic_changed = self.mapper.deleted_edge(self.g, type)
        if semantic_changed:
            self._request_sync()

        # console.print(f"DELETE EDGE: {fr} to {type} {type}", style='green')
