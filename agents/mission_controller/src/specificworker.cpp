// Mission Controller
/*
 *    Copyright (C) 2026 by YOUR NAME HERE
 *
 *    This file is part of RoboComp
 *
 *    RoboComp is free software: you can redistribute it and/or modify
 *    it under the terms of the GNU General Public License as published by
 *    the Free Software Foundation, either version 3 of the License, or
 *    (at your option) any later version.
 *
 *    RoboComp is distributed in the hope that it will be useful,
 *    but WITHOUT ANY WARRANTY; without even the implied warranty of
 *    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *    GNU General Public License for more details.
 *
 *    You should have received a copy of the GNU General Public License
 *    along with RoboComp.  If not, see <http://www.gnu.org/licenses/>.
 */


#include "specificworker.h"
#include <QTimer>
#include <QMessageBox>
#include <fstream>
#include <chrono>
#include <thread>
#include <iomanip>
#include <sstream>
#include <ctime>
#include <dirent.h>
#include <sys/stat.h>
#include <random>
#include <algorithm>
#include <filesystem>

SpecificWorker::SpecificWorker(const ConfigLoader& configLoader, TuplePrx tprx, bool startup_check) : GenericWorker(configLoader, tprx)
{
	qInstallMessageHandler([](QtMsgType, const QMessageLogContext&, const QString&) {});

	this->startup_check_flag = startup_check;
	if(this->startup_check_flag)
	{
		this->startup_check();
	}
	else
	{
		#ifdef HIBERNATION_ENABLED
			hibernationChecker.start(500);
		#endif
		
		// Example statemachine:
		/***
		//Your definition for the statesmachine (if you dont want use a execute function, use nullptr)
		states["CustomState"] = std::make_unique<GRAFCETStep>("CustomState", period, 
															std::bind(&SpecificWorker::customLoop, this),  // Cyclic function
															std::bind(&SpecificWorker::customEnter, this), // On-enter function
															std::bind(&SpecificWorker::customExit, this)); // On-exit function

		//Add your definition of transitions (addTransition(originOfSignal, signal, dstState))
		states["CustomState"]->addTransition(states["CustomState"].get(), SIGNAL(entered()), states["OtherState"].get());
		states["Compute"]->addTransition(this, SIGNAL(customSignal()), states["CustomState"].get()); //Define your signal in the .h file under the "Signals" section.

		//Add your custom state
		statemachine.addState(states["CustomState"].get());
		***/

		statemachine.setChildMode(QState::ExclusiveStates);
		statemachine.start();

		auto error = statemachine.errorString();
		if (error.length() > 0){
			qWarning() << error;
			throw error;
		}
	}
}

SpecificWorker::~SpecificWorker()
{
	std::cout << "Destroying SpecificWorker" << std::endl;
	//G->write_to_json_file("./"+agent_name+".json");
}


void SpecificWorker::initialize()
{
    std::cout << "initialize worker" << std::endl;
	GenericWorker::initialize();
	G = Graphs.at("work");
	mission_graph = Graphs.at("episodic");
	
	// Load historic graph for debugger
	historic_graph = Graphs.at("debugger");
	
	// Initialize historic manager (viewer is created automatically by config)
	if (historic_graph)
	{
		// Create historic manager with LRU cache size 50
		historic_manager = std::make_unique<HistoricManager>(historic_graph, 50);
		std::cout << "Historic manager initialized" << std::endl;
		
		// Ensure completed_missions folder exists for later use
		system("mkdir -p ./completed_missions");
	}

	//dsr update signals
	//connect(G.get(), &DSR::DSRGraph::update_node_signal, this, &SpecificWorker::modify_node_slot);
	//connect(G.get(), &DSR::DSRGraph::update_edge_signal, this, &SpecificWorker::modify_edge_slot);
	//connect(G.get(), &DSR::DSRGraph::update_node_attr_signal, this, &SpecificWorker::modify_node_attrs_slot);
	//connect(G.get(), &DSR::DSRGraph::update_edge_attr_signal, this, &SpecificWorker::modify_edge_attrs_slot);
	//connect(G.get(), &DSR::DSRGraph::del_edge_signal, this, &SpecificWorker::del_edge_slot);
	//connect(G.get(), &DSR::DSRGraph::del_node_signal, this, &SpecificWorker::del_node_slot);

	/***
	Custom Widget
	In addition to the predefined viewers, Graph Viewer allows you to add various widgets designed by the developer.
	The add_custom_widget_to_dock method is used. This widget can be defined like any other Qt widget,
	either with a QtDesigner or directly from scratch in a class of its own.
	The add_custom_widget_to_dock method receives a name for the widget and a reference to the class instance.
	***/

	//graph_viewers.at("")->add_custom_widget_to_dock("CustomWidget", &custom_widget);
	//graph_viewer = std::make_unique<DSR::DSRViewer>(this, G, current_opts, main);
	//graph_viewer->add_custom_widget_to_dock("CustomWidget", &custom_widget);

	mission_controller_ui.setupUi(&mission_controller_widget);
	historic_debugger_ui.setupUi(&historic_debugger_widget);

	// Agregar el widget personalizado en el dock de la ventana episodic
	if (!graph_viewers.empty()) {
		graph_viewers.at("episodic")->add_custom_widget_to_dock("Mission Controller", &mission_controller_widget);
		graph_viewers.at("debugger")->add_custom_widget_to_dock("Historic Debugger", &historic_debugger_widget);
		windows.at("debugger")->hide();;
	}

	model = new MissionModel(this);
	delegate = new MissionDelegate(this);

	mission_controller_ui.mission_list->setModel(model);
	mission_controller_ui.mission_list->setItemDelegate(delegate);

	// UI START/STOP buttons
	connect(delegate, &MissionDelegate::missionToggleClicked, this, [this](int row)
	{
		Mission m = model->getMission(row);

		// If RUNNING, stop it.
		if (m.status == MissionStatus::RUNNING)
		{
			const std::string mission_type = m.type.toStdString();

			if (active_mission_row == row) { 
				stop_active_mission();
			}

			// Autopilot
			if (autopilot_enabled && mission_type == "follow_person") {
				if (mission_controller_ui.simulate_structural_failure_checkbox->isChecked()) {
					std::cout << "[AUTOPILOT] follow_person is stopped and a structural failure is simulated. Creating search_cause." << std::endl;
					create_search_problem_cause_mission();
				}
			}
			else if (autopilot_enabled && mission_type == "Search Problem Cause") {
				std::cout << "[AUTOPILOT] Resetting autopilot." << std::endl;
				disable_autopilot_and_reset();
			}
		}
		// If not RUNNING, activate it (with preemption if needed)
		else if (m.status != MissionStatus::COMPLETED)
		{
			uint64_t new_mission_id = 0;
			if (mission_row_to_node_id.count(row) > 0) {
				new_mission_id = mission_row_to_node_id[row];
			}
			
			if (new_mission_id == 0) {
				std::cerr << "Mission ID not found for row " << row << std::endl;
				return;
			}
			
			// Activate through scheduler (handles preemption automatically)
			auto result = mission_scheduler.activateMission(new_mission_id);
			if (!result.success) {
				std::cerr << "Failed to activate mission" << std::endl;
				return;
			}
			
			// If preemption occurred, handle the preempted mission
			if ((result.preempted_existing || active_mission_row >= 0) && active_mission_row != row) {
				if (result.preempted_existing){
					std::cout << "\n[PREEMPTION] Mission \"" << model->getMission(row).name.toStdString() << "\" is PREEMPTING current mission" << std::endl;
				}
				stop_active_mission(); 
			}
			
			// Activate new mission
			active_mission_row = row;
			mission_start_time = std::chrono::steady_clock::now();
			mission_timing_active = true;  // Start timing this mission
			mission_accumulated_time = 0.0f; // Read saved elapsed_time to resume

			try {
				auto mission_opt = mission_graph->get_node(new_mission_id);
				if (mission_opt.has_value()) {
					auto mission = mission_opt.value();
					auto elapsed_attr_iter = mission.attrs().find("elapsed_time");
					if (elapsed_attr_iter != mission.attrs().end()) {
						mission_accumulated_time = std::get<float>(elapsed_attr_iter->second.value());
						std::cout << "    ✓ Resumed from saved elapsed time: " << mission_accumulated_time << "s" << std::endl;
					}
				}
			} catch (const std::exception& e) {
				std::cerr << "Error reading mission elapsed_time: " << e.what() << std::endl;
			}
			
			model->setMissionStatus(row, MissionStatus::RUNNING);
			model->setMissionElapsedTime(row, mission_accumulated_time);
			
			// Handshake with episodic_memory for recording
			create_mission_target_edge(new_mission_id);
			update_mission_status_episodic(new_mission_id, "running");
			handshake_waiting_mission_id = new_mission_id;

			std::cout << "[ACTIVATION] ✓ Mission \"" << model->getMission(row).name.toStdString() << "\" awaiting episodic_memory handshake..." << std::endl;
			
			mission_scheduler.setCurrentMission(new_mission_id);
		}
	});

	// UI COMPLETE button
	connect(delegate, &MissionDelegate::missionCompletedClicked, this, [this](int row)
	{
		// Skip if already completed
		if (model->getMission(row).status == MissionStatus::COMPLETED) return;
		
		// Stop mission if it's currently active
		if (mission_row_to_node_id.count(row) > 0) {
			uint64_t mission_id = mission_row_to_node_id[row];

			// Igual que el cierre por proximidad del agente: su afordance pasa a false y el robot se para.
			// last_aff_interacting_state a false para que el monitor no lo tome por un segundo cierre.
			on_stopMission_clicked(mission_id);
			last_aff_interacting_state = false;

			// If this mission is currently active, request completion through the scheduler
			if (mission_id == mission_scheduler.getActiveMissionId()) {
				std::cout << "[CIERRE] causa=boton COMPLETAR (UI), mision activa id=" << mission_id << std::endl;
				mission_scheduler.requestMissionCompletion(mission_id);
			}
			// If this mission is not active, just mark it as completed (scheduler will handle it)
			else {
				std::cout << "[CIERRE] causa=boton COMPLETAR (UI), mision no activa id=" << mission_id << std::endl;
				mission_scheduler.completeMission(mission_id);
				ExecutionEventData ev{ExecutionEvent::MISSION_COMPLETED, mission_id, get_mission_type_from_id(mission_id)};
				handle_scheduler_event(ev);
			}

		}
	});

	// UI ADD MISSION button
	connect(mission_controller_ui.add_mission_button, &QPushButton::clicked, this, [this]()
	{
		// Open a dialog to add a new mission
		QDialog dialog(&mission_controller_widget);
		Ui::AddMissionDialog dialog_ui;
		dialog_ui.setupUi(&dialog);

		// Populate mission types in the combo box
		dialog_ui.mission_name->clear();
		auto available = getAvailableMissions();
		if (available.empty())
		{
			// No predefined missions, allow custom input
			dialog_ui.mission_name->setEditable(true);
		}
		else
		{ 
			for (const auto& mission : available) { dialog_ui.mission_name->addItem(QString::fromStdString(mission)); }
		}

		if (dialog.exec() == QDialog::Accepted)
		{
			// Retrieve mission details from the dialog
			QString customName = dialog_ui.mission_custom_name->text();
			QString missionType = dialog_ui.mission_name->currentText();
			int priority = dialog_ui.mission_priority->currentIndex();  // 0=Critical, 1=High, 2=Normal, 3=Low, 4=Very Low
			
			if (customName.isEmpty()) { customName = missionType; }
			
			// Convert priority index to priority value: Critical=5, High=4, Normal=3, Low=2, VeryLow=1
			int priority_value = 5 - priority;
			
			Mission newMission{customName, missionType, 0.0f, MissionStatus::IDLE, priority_value};
			int row = model->rowCount();  // Get future row index
			model->addMission(newMission);
			
			// Insert mission node in episodic graph with status="pending"
			insert_mission_node_episodic(customName.toStdString(), row, priority_value);
			
			on_setMission_clicked();
		}
	});
	// Create a QTimer for mission timing updates
	mission_timer = new QTimer(this);

	// Connect debugger scrollbars and search
	connect(historic_debugger_ui.local_changes_scroll_bar, &QScrollBar::valueChanged, this, &SpecificWorker::local_changes_management);
	connect(historic_debugger_ui.global_changes_scroll_bar, &QScrollBar::valueChanged, this, &SpecificWorker::global_changes_management);
	connect(historic_debugger_ui.time_input, &QLineEdit::returnPressed, this, &SpecificWorker::on_time_search);
	
	// UI LOAD IN DEBUGGER button 
	if (mission_controller_ui.load_in_debugger_button)
	{
		// Always enabled - check mission status when clicked
		mission_controller_ui.load_in_debugger_button->setEnabled(true);
		
		connect(mission_controller_ui.load_in_debugger_button, &QPushButton::clicked, this, [this]()
		{
			QModelIndex current_index = mission_controller_ui.mission_list->currentIndex();
			if (current_index.isValid())
			{
				load_mission_in_debugger(current_index.row());
			}
			else
			{
				QMessageBox::warning(&mission_controller_widget, "Warning", "Please select a mission first");
			}
		});
	}
	
	// UI AUTOPILOT toggle button
	connect(mission_controller_ui.autopilot_toggle_button, &QPushButton::clicked, this, [this]()
	{
		autopilot_enabled = !autopilot_enabled;
		
		// Update button appearance and text
		if (autopilot_enabled) {
			// Initialize scheduler's autopilot orchestration
			mission_scheduler.setAutopilotEnabled(true);
				photos_done = false;
				create_or_check_follow_person_mission();
			
			mission_controller_ui.autopilot_toggle_button->setText("ON");
			mission_controller_ui.autopilot_toggle_button->setStyleSheet(
				"QPushButton {"
				"    background-color: #4CAF50;"
				"    color: white;"
				"    border: none;"
				"    border-radius: 5px;"
				"    padding: 8px 16px;"
				"    font-weight: bold;"
				"}"
				"QPushButton:hover {"
				"    background-color: #45a049;"
				"}"
				"QPushButton:pressed {"
				"    background-color: #3d8b40;"
				"}"
			);
			std::cout << "[AUTOPILOT] ✓ Autopilot mode ENABLED - State machine initialized" << std::endl;
		} else {
			disable_autopilot_and_reset();
		}
	});
	
	std::cout << "Historic debugger widget initialized" << std::endl;

    /////////GET PARAMS, OPEND DEVICES....////////
    //int period = configLoader.get<int>("Period.Compute") //NOTE: If you want get period of compute use getPeriod("compute")
    //std::string device = configLoader.get<std::string>("Device.name") 

	// Seconds the follow_person recording keeps after an unexplained change before the autopilot closes it.
	loss_recording_seconds = configLoader.get<double>("Autopilot_loss_recording_seconds");
	std::cout << "Autopilot loss recording: " << loss_recording_seconds << " s" << std::endl;
	try { autopilot_continuous = configLoader.get<bool>("Autopilot_continuous"); } catch (...) {}
	try { departure_distance = configLoader.get<double>("Autopilot_departure_distance"); } catch (...) {}
	try { departure_seconds = configLoader.get<double>("Autopilot_departure_seconds"); } catch (...) {}
	try { departure_lost_seconds = configLoader.get<double>("Autopilot_departure_lost_seconds"); } catch (...) {}
	try { departure_lost_retries = configLoader.get<int>("Autopilot_departure_lost_retries"); } catch (...) {}
	std::cout << "Autopilot continuous: " << autopilot_continuous << " (nuevo follow_person con la persona a > "
	          << departure_distance << " m durante " << departure_seconds << " s)" << std::endl;
	rt_api = G->get_rt_api();

	// Initialize mission timer for real-time updates
	mission_timer = new QTimer(this);
	connect(mission_timer, &QTimer::timeout, this, &SpecificWorker::updateMissionTime);
	mission_timer->start(10);
	
	// Register scheduler event callback (refactored autopilot integration)
	mission_scheduler.setEventCallback([this](const ExecutionEventData& event) {
		this->handle_scheduler_event(event);
	});
}



void SpecificWorker::compute()
{
	// Main orchestration: Let the scheduler handle all state machine logic
	// This is now a clean, simple loop that delegates to the integrated scheduler
	
	// Check for handshake completion (episodic_memory confirmation)
	check_recording_handshake();
	
	if (autopilot_enabled)
	{
		// Execute one step of the scheduler's state machine
		// Events are fired via callback (handle_scheduler_event)
		mission_scheduler.executionStep();
		
		// Monitor mission execution state (aff_interacting, mission status)
		monitor_mission_execution_state();
		if (autopilot_continuous && autopilot_enabled)
			monitor_person_departure();
	}
	else
		monitor_manual_mission();
}

void SpecificWorker::monitor_manual_mission()
{
	// Mision lanzada a mano: el scheduler no la tiene como activa y el monitor del autopilot no la ve.
	// Su afordance de true a false (cierre por proximidad del robot) la completa como el boton COMPLETAR.
	if (active_mission_row < 0 || mission_row_to_node_id.count(active_mission_row) == 0)
	{
		manual_aff_mission = 0;
		return;
	}
	const int row = active_mission_row;
	const uint64_t mission_id = mission_row_to_node_id[row];
	if (model->getMission(row).status == MissionStatus::COMPLETED)
		return;
	const std::string type = get_mission_type_from_id(mission_id);
	if (type != "follow_person" && type != "Take Photos")
		return;
	auto aff = affordance_of_mission(mission_id);
	if (!aff.has_value())
		return;
	auto interacting = G->get_attrib_by_name<aff_interacting_att>(aff.value());
	if (!interacting.has_value())
		return;

	// Mision nueva: se toma su estado actual como referencia
	if (mission_id != manual_aff_mission)
	{
		manual_aff_mission = mission_id;
		manual_aff_state = interacting.value();
		return;
	}
	// Perder la botella tambien apaga follow_me: eso es el caso unexplained, no el final (igual que el autopilot)
	const bool bottle_lost = type == "follow_person" && !bottle_rt_exists() && !concept_known();
	if (manual_aff_state && !interacting.value() && !bottle_lost)
	{
		std::cout << "[CIERRE] causa=afordance " << aff->name() << " (" << aff->id()
		          << ") paso a aff_interacting=false, mision manual " << type << " id=" << mission_id << std::endl;
		manual_aff_state = false;
		on_stopMission_clicked(mission_id);
		mission_scheduler.completeMission(mission_id);
		ExecutionEventData ev{ExecutionEvent::MISSION_COMPLETED, mission_id, type};
		handle_scheduler_event(ev);
		return;
	}
	manual_aff_state = interacting.value();
}

void SpecificWorker::handle_scheduler_event(const ExecutionEventData& event)
{
	// Refactored autopilot handlers - now driven by scheduler events instead of state machine
	switch (event.event) {
		case ExecutionEvent::MISSION_SELECTED:
			std::cout << "[SCHEDULER] Mission selected: id=" << event.mission_id << " type=" << event.mission_type << std::endl;
			break;
		
		case ExecutionEvent::MISSION_ACTIVATED:
		{
			std::cout << "[SCHEDULER] Mission activated: id=" << event.mission_id << std::endl;

			// Update UI: Find row for this mission and mark as RUNNING
			for (auto& [row, mission_id] : mission_row_to_node_id) {
				if (mission_id == event.mission_id) {
					model->setMissionStatus(row, MissionStatus::RUNNING);
					active_mission_row = row;

					mission_accumulated_time = 0.0f;
					try {
						auto mission_opt = mission_graph->get_node(event.mission_id);
						if (mission_opt.has_value()) {
							auto mission = mission_opt.value();
							auto elapsed_attr_iter = mission.attrs().find("elapsed_time");
							if (elapsed_attr_iter != mission.attrs().end()) {
								mission_accumulated_time = std::get<float>(elapsed_attr_iter->second.value());
							}
						}
					} catch (const std::exception& e) {
						std::cerr << "Error reading mission elapsed_time: " << e.what() << std::endl;
					}
					model->setMissionElapsedTime(row, mission_accumulated_time);
					mission_timing_active = true;
					break;
				}
			}

			// Create TARGET edge for EM to detect this mission
			std::cout << "[MC→EM] Creating TARGET edge for mission " << event.mission_id << std::endl;
			create_mission_target_edge(event.mission_id);

			// TARGET en el mundo para los concept_*: activar o reanudar una mision recupera su
			// propio objetivo (el concepto de su afordance), no el de la ultima mision creada.
			if (auto concept_id = mission_target_concept(event.mission_id); concept_id.has_value())
				set_dsr_target_edge(concept_id.value());

			// Update DSR status
			update_mission_status_episodic(event.mission_id, "running");

			// Start checking for handshake completion
			handshake_waiting_mission_id = event.mission_id;

			// Mark mission start time
			mission_start_time = std::chrono::steady_clock::now();
			break;
		}
		
		case ExecutionEvent::MISSION_RUNNING: {
			// Handshake with episodic_memory complete, monitoring can begin
			const std::string mission_type = get_mission_type_from_id(event.mission_id);
			follow_person_active = (mission_type == "follow_person");
			if (mission_type == "follow_person" || mission_type == "Take Photos") {
				last_aff_interacting_state = true;
			}
			check_affordance_and_complete_handshake();
			break;
		}
		
		case ExecutionEvent::MISSION_COMPLETED:
		{
			std::cout << "[SCHEDULER] Mission completed: id=" << event.mission_id << std::endl;
			const std::string completed_type = get_mission_type_from_id(event.mission_id);
			// Estado al cerrar, venga de donde venga: su afordance y el TARGET del mundo.
			{
				std::cout << "[CIERRE] " << completed_type << " id=" << event.mission_id;
				if (auto it = mission_affordance.find(event.mission_id); it != mission_affordance.end())
				{
					auto aff = G->get_node(it->second);
					auto interacting = aff.has_value() ? G->get_attrib_by_name<aff_interacting_att>(aff.value()) : std::nullopt;
					std::cout << " | afordance " << (aff.has_value() ? aff->name() : std::string("(borrada)"))
					          << " aff_interacting=" << (interacting.has_value() ? std::to_string(interacting.value()) : "?");
				}
				else
					std::cout << " | sin afordance atada";
				std::cout << " | TARGET del mundo: " << G->get_edges_by_type("TARGET").size() << std::endl;
			}
			// The concept's lifecycle (creation/deletion) belongs to semantic, not
			// mission_controller; here we only release the TARGET edge we created for the mission.
			if (completed_type == "Take Photos") {
				delete_active_target_edge();
			}
			// Tras las fotos se vuelve a seguir a la persona, y es ese follow_person el que cierra
			// la cadena: el robot ya conoce el bache y tiene que esquivarlo.
			if (completed_type == "Take Photos") {
				photos_done = true;
			}
			const bool chain_finished = (completed_type == "follow_person" && photos_done);
			// In the semantic memory loop one pass is one autopilot run: it ends when follow_person
			// reaches the person without an unexplained change, or when the search for one is resolved
			// without a concept to photograph (no photo chain).
			const bool reached = completed_type == "follow_person" && !unexplained_seen_at.has_value();
			const bool resolved = completed_type == "Search Problem Cause" && !concept_known();
			if (chain_finished || reached || resolved)
				end_autopilot_pass(completed_type);

			// Update UI: Find row for this mission and mark as COMPLETED
			for (auto& [row, mission_id] : mission_row_to_node_id) {
				if (mission_id == event.mission_id) {
					// Calculate final elapsed time
					float total_time = mission_accumulated_time;
					if (mission_timing_active) {
						auto now = std::chrono::steady_clock::now();
						auto elapsed = std::chrono::duration<float>(now - mission_start_time).count();
						total_time += elapsed;
						mission_timing_active = false;
					}

					// Update UI status and time
					model->setMissionElapsedTime(row, total_time);
					model->setMissionStatus(row, MissionStatus::COMPLETED);
					active_mission_row = -1;
					mission_accumulated_time = total_time;
					break;
				}
			}

			// Calculate and save elapsed time
			{
				auto mission_opt = mission_graph->get_node(event.mission_id);
				if (mission_opt.has_value()) {
					auto mission = mission_opt.value();
					DSR::Attribute elapsed_attr;
					elapsed_attr.value(mission_accumulated_time);
					mission.attrs()["elapsed_time"] = elapsed_attr;
					mission_graph->update_node(mission);
				}
			}
			// Update mission status to "completed" in episodic graph
			update_mission_status_episodic(event.mission_id, "completed");
			// Cleanup TARGET edge - CRITICAL: This signals EM to exit RECORDING state
			delete_mission_target_edge(event.mission_id);
			mission_accumulated_time = 0;
			// Reset waiting_mission state to allow creating new missions
			waiting_mission_row = -1;
			waiting_mission_id = 0;
			follow_person_active = false;

			// Despues de limpiar el estado de espera: create_or_check_follow_person_mission no crea
			// nada mientras waiting_mission_row siga apuntando a una mision.
			if (completed_type == "Take Photos") {
				std::cout << "[AUTOPILOT] Take Photos completed. Creating follow_person again." << std::endl;
				create_or_check_follow_person_mission();
			}
			break;
		}

		case ExecutionEvent::FALLBACK_CREATED:
			std::cout << "[SCHEDULER] Fallback disabled in one-shot autopilot mode" << std::endl;
			break;
		
		case ExecutionEvent::HANDSHAKE_TIMEOUT:
			std::cout << "[SCHEDULER] Handshake timeout for mission: id=" << event.mission_id << std::endl;
			// Unlike MISSION_COMPLETED, the scheduler removes this mission without going
			// through completeMission() - clean up its episodic TARGET edge here too, or
			// episodic_memory is left thinking a previous recording session is still open.
			delete_mission_target_edge(event.mission_id);
			// Cleanup waiting state when handshake fails
			if (event.mission_id == handshake_waiting_mission_id) {
				handshake_waiting_mission_id = 0;
				waiting_mission_row = -1;
				waiting_mission_id = 0;
			}
			break;
	}
}




void SpecificWorker::emergency()
{
    std::cout << "Emergency worker" << std::endl;
    //emergencyCODE
    //
    //if (SUCCESSFUL) //The componet is safe for continue
    //  emmit goToRestore()
}



//Execute one when exiting to emergencyState
void SpecificWorker::restore()
{
    std::cout << "Restore worker" << std::endl;
    //restoreCODE
    //Restore emergency component

}


int SpecificWorker::startup_check()
{
	std::cout << "Startup check" << std::endl;
	QTimer::singleShot(200, QCoreApplication::instance(), SLOT(quit()));
	return 0;
}

void SpecificWorker::on_setMission_clicked()
{
	// Get robot node
	auto robot_node = G->get_node("robot");
	// Get person node
	auto person_node = G->get_node("person");
	
	if (robot_node.has_value() && person_node.has_value()) {
		delete_active_target_edge();
		DSR::Edge new_target_edge;
		new_target_edge.from(robot_node.value().id());
		new_target_edge.to(person_node.value().id());
		new_target_edge.type("TARGET");
		G->insert_or_assign_edge(new_target_edge);
	}
	else {
		std::cout << "Robot or person node not found in DSR." << std::endl;
	}
}

// Clave comparable con aff_mission: minusculas y '_' por espacios ("Take Photos" -> "take_photos")
static std::string mission_key(std::string type)
{
	std::transform(type.begin(), type.end(), type.begin(),
	               [](unsigned char c) { return c == ' ' ? '_' : static_cast<char>(std::tolower(c)); });
	return type;
}

std::optional<uint64_t> SpecificWorker::concept_of_affordance(uint64_t affordance_id) const
{
	for (const auto& edge : G->get_edges_by_type("has_intention"))
		if (edge.to() == affordance_id)
			return edge.from();
	return std::nullopt;
}

std::vector<DSR::Node> SpecificWorker::find_affordances_for_mission(const std::string& mission_type) const
{
	std::vector<DSR::Node> found;
	const std::string key = mission_key(mission_type);
	for (const auto& node : G->get_nodes_by_type("affordance"))
	{
		auto it = node.attrs().find("aff_mission");
		if (it == node.attrs().end())
			continue;
		try {
			if (mission_key(std::get<std::string>(it->second.value())) == key && concept_of_affordance(node.id()).has_value())
				found.push_back(node);
		} catch (const std::bad_variant_access&) {}  // aff_mission que no es texto: se ignora
	}
	return found;
}

bool SpecificWorker::affordance_busy(uint64_t affordance_id) const
{
	for (const auto& [mission_id, bound_id] : mission_affordance)
	{
		if (bound_id != affordance_id)
			continue;
		for (const auto& [row, id] : mission_row_to_node_id)
			if (id == mission_id && model->getMission(row).status != MissionStatus::COMPLETED)
				return true;
	}
	return false;
}

std::optional<DSR::Node> SpecificWorker::affordance_of_mission(uint64_t mission_id)
{
	if (auto it = mission_affordance.find(mission_id); it != mission_affordance.end())
		if (auto node = G->get_node(it->second); node.has_value())
			return node;

	// Sin atar (p. ej. follow_me nace cuando concept_person ve el TARGET): la primera libre de su
	// tipo; si todas estan atadas se comparte, porque solo hay una mision activa a la vez.
	auto candidates = find_affordances_for_mission(get_mission_type_from_id(mission_id));
	if (candidates.empty())
		return std::nullopt;
	auto chosen = std::find_if(candidates.begin(), candidates.end(),
	                           [this](const DSR::Node& n) { return !affordance_busy(n.id()); });
	const DSR::Node& node = chosen != candidates.end() ? *chosen : candidates.front();
	mission_affordance[mission_id] = node.id();
	std::cout << "[AFFORDANCE] Mission " << mission_id << " -> " << node.name() << std::endl;
	return node;
}

std::optional<uint64_t> SpecificWorker::mission_target_concept(uint64_t mission_id)
{
	if (auto affordance = affordance_of_mission(mission_id); affordance.has_value())
		return concept_of_affordance(affordance->id());
	// follow_person sin afordance aun: su objetivo es la persona, y concept_person crea follow_me al ver el TARGET
	if (mission_key(get_mission_type_from_id(mission_id)) == "follow_person")
		if (auto person = G->get_node("person"); person.has_value())
			return person->id();
	return std::nullopt;
}

bool SpecificWorker::concept_known() const
{
	return !find_affordances_for_mission("Take Photos").empty();
}

bool SpecificWorker::on_startMission_clicked(uint64_t mission_id)
{
	if (auto affordance_node_opt = affordance_of_mission(mission_id); affordance_node_opt.has_value())
	{
		mission_start_time = std::chrono::steady_clock::now();
		DSR::Node affordance_node = affordance_node_opt.value();
		G->add_or_modify_attrib_local<aff_interacting_att>(affordance_node, true);
		G->update_node(affordance_node);
		return true;
	}
	// Affordance not created yet (its owning agent hasn't caught up). Caller should retry.
	return false;
}

void SpecificWorker::on_stopMission_clicked(uint64_t mission_id)
{
	if (auto affordance_node_opt = affordance_of_mission(mission_id); affordance_node_opt.has_value())
	{
		DSR::Node affordance_node = affordance_node_opt.value();
		G->add_or_modify_attrib_local<aff_interacting_att>(affordance_node, false);
		G->update_node(affordance_node);
	}
}

void SpecificWorker::modify_node_attrs_slot(std::uint64_t id, const std::vector<std::string>& att_names)
{
    // Solo la afordance atada a la mision activa
    auto node = G->get_node(id);
    auto active_affordance = affordance_of_mission(mission_scheduler.getActiveMissionId());
    if (!node.has_value() || !active_affordance.has_value() || active_affordance->id() != id)
		return;

    bool relevant = std::any_of(att_names.begin(), att_names.end(), [](const std::string& s){
        return s == "aff_interacting";
    });

    if (!relevant) return;

    auto interacting = G->get_attrib_by_name<aff_interacting_att>(node.value());
    if (!interacting.has_value())
		return;

    bool is_running = interacting.value();

    if (active_mission_row >= 0)
    {
        if (!is_running && model->getMission(active_mission_row).status == MissionStatus::RUNNING)
        {
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration<float>(now - mission_start_time).count();
            mission_accumulated_time += elapsed;
        }
        
        model->setMissionStatus(active_mission_row,
            is_running ? MissionStatus::RUNNING : MissionStatus::STOPPED);

        if (!is_running)
            active_mission_row = -1;
    }
}


void SpecificWorker::updateMissionTime()
{
    if (active_mission_row >= 0)
    {
        Mission m = model->getMission(active_mission_row);
        
        if (m.status == MissionStatus::RUNNING)
        {
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration<float>(now - mission_start_time).count();
            float totalTime = mission_accumulated_time + elapsed;
            
            model->setMissionElapsedTime(active_mission_row, totalTime);
        }
    }
}

// ============= DEBUGGER METHODS =============

void SpecificWorker::load_mission_changes(const std::string filename) {
	std::ifstream in_file(filename);
	if (!in_file.is_open()) { 
		std::cerr << "Error: File " << filename << " couldn't be open for reading." << std::endl; 
		return; 
	}

	std::string line;
	int line_count = 0;
	while (std::getline(in_file, line)) {
		line_count++;

		if (line.empty())
			continue;

		try {
			if (auto data_ptr = DSRDecoder::decode(line); data_ptr)
				decoded_data[data_ptr->timestamp] = *data_ptr;
		} 
		catch (const std::exception &e) {
			std::cerr << "Error decoding line " << line_count << ": " << e.what() << std::endl;
		}
	}

	in_file.close();
	std::cout << "File " << filename << " loaded with " << decoded_data.size() << " events." << std::endl;
	
	if (historic_manager && !decoded_data.empty())
	{
		historic_manager->index_file(filename);
		std::cout << "Historic manager indexed " << historic_manager->get_keyframe_count() << " keyframes" << std::endl;
		
		// Configure scrollbars to match loaded mission
		size_t keyframe_count = historic_manager->get_keyframe_count();
		if (keyframe_count > 0)
		{
			historic_debugger_ui.global_changes_scroll_bar->blockSignals(true);
			historic_debugger_ui.global_changes_scroll_bar->setMaximum(static_cast<int>(keyframe_count - 1));
			historic_debugger_ui.global_changes_scroll_bar->setValue(0);
			historic_debugger_ui.global_changes_scroll_bar->blockSignals(false);
			
			// Load first keyframe
			global_changes_management(0);
		}
	}
}

void SpecificWorker::display_debugger_graph() {
	if (!historic_manager || historic_value < 0) return;
	
	size_t keyframe_idx = static_cast<size_t>(historic_value);
	if (keyframe_idx >= historic_manager->get_keyframe_count()) return;
	
	historic_manager->load_keyframe(keyframe_idx, true);
	std::cout << "Displaying keyframe " << keyframe_idx << std::endl;
}

void SpecificWorker::local_changes_management(int value) {
	if (!historic_manager) return;
	
	int keyframe_idx = historic_debugger_ui.global_changes_scroll_bar->value();
	size_t local_count = historic_manager->get_local_changes_count(static_cast<size_t>(keyframe_idx));

	historic_manager->load_keyframe(static_cast<size_t>(keyframe_idx), false);

	if (value > 0)
		historic_manager->apply_local_changes_up_to(static_cast<size_t>(keyframe_idx), static_cast<size_t>(value - 1));

	if (value > 0 && local_count > 0) {
		auto [ts, type] = historic_manager->get_local_change_info(static_cast<size_t>(keyframe_idx), static_cast<size_t>(value - 1));
		historic_debugger_ui.local_display_label->setText(
			QString("%1 / %2 - %3").arg(value).arg(local_count).arg(QString::fromStdString(type)));
		uint64_t t0 = historic_manager->get_keyframe_timestamp(0);
		double seconds = (ts > t0) ? static_cast<double>(ts - t0) / 1e9 : 0.0;
		historic_debugger_ui.time_input->setText(QString::number(seconds, 'f', 3));
	} else {
		historic_debugger_ui.local_display_label->setText(QString("0 / %1").arg(local_count));
		uint64_t t0 = historic_manager->get_keyframe_timestamp(0);
		uint64_t ts = historic_manager->get_keyframe_timestamp(static_cast<size_t>(keyframe_idx));
		double seconds = (ts > t0) ? static_cast<double>(ts - t0) / 1e9 : 0.0;
		historic_debugger_ui.time_input->setText(QString::number(seconds, 'f', 3));
	}
}

void SpecificWorker::global_changes_management(int value) {
	if (!historic_manager) return;
	
	size_t total = historic_manager->get_keyframe_count();
	if (value < 0 || static_cast<size_t>(value) >= total) return;  // Validate range
	
	historic_manager->load_keyframe(static_cast<size_t>(value), false);
	update_local_scrollbar(static_cast<size_t>(value));

	historic_debugger_ui.local_changes_scroll_bar->blockSignals(true);
	historic_debugger_ui.local_changes_scroll_bar->setValue(0);
	historic_debugger_ui.local_changes_scroll_bar->blockSignals(false);

	historic_debugger_ui.global_display_label->setText(QString("%1 / %2").arg(value + 1).arg(total));

	uint64_t t0 = historic_manager->get_keyframe_timestamp(0);
	uint64_t ts = historic_manager->get_keyframe_timestamp(static_cast<size_t>(value));
	double seconds = (ts > t0) ? static_cast<double>(ts - t0) / 1e9 : 0.0;
	historic_debugger_ui.time_input->setText(QString::number(seconds, 'f', 3));
}

void SpecificWorker::update_local_scrollbar(size_t keyframe_idx) {
	if (!historic_manager) return;
	
	size_t local_count = historic_manager->get_local_changes_count(keyframe_idx);
	size_t total_kf = historic_manager->get_keyframe_count();

	historic_debugger_ui.local_changes_scroll_bar->setMaximum(static_cast<int>(local_count));
	historic_debugger_ui.local_display_label->setText(QString("0 / %1").arg(local_count));
	historic_debugger_ui.global_display_label->setText(QString("%1 / %2").arg(keyframe_idx + 1).arg(total_kf));
}

void SpecificWorker::on_time_search() {
	if (!historic_manager) return;
	
	QString time_str = historic_debugger_ui.time_input->text();
	bool ok = false;
	double seconds = time_str.toDouble(&ok);

	if (!ok) {
		std::cerr << "Invalid time input: " << time_str.toStdString() << std::endl;
		return;
	}

	uint64_t t0 = historic_manager->get_keyframe_timestamp(0);
	uint64_t target_timestamp = t0 + static_cast<uint64_t>(seconds * 1e9);

	std::cout << "Searching for time " << seconds << "s (ns: " << target_timestamp << ")" << std::endl;

	auto keyframe_idx_opt = historic_manager->find_keyframe_at_or_before(target_timestamp);
	if (!keyframe_idx_opt.has_value()) {
		std::cerr << "No keyframe found before target timestamp" << std::endl;
		return;
	}

	size_t keyframe_idx = keyframe_idx_opt.value();
	uint64_t kf_timestamp = historic_manager->get_keyframe_timestamp(keyframe_idx);

	historic_manager->load_keyframe(keyframe_idx, false);

	historic_debugger_ui.global_changes_scroll_bar->blockSignals(true);
	historic_debugger_ui.global_changes_scroll_bar->setValue(static_cast<int>(keyframe_idx));
	historic_debugger_ui.global_changes_scroll_bar->blockSignals(false);

	size_t total_kf = historic_manager->get_keyframe_count();
	historic_debugger_ui.global_display_label->setText(QString("%1 / %2").arg(keyframe_idx + 1).arg(total_kf));

	size_t local_count = historic_manager->get_local_changes_count(keyframe_idx);
	historic_debugger_ui.local_changes_scroll_bar->setMaximum(static_cast<int>(local_count));

	auto local_change_idx_opt = historic_manager->find_local_change_closest(keyframe_idx, target_timestamp);
	uint64_t actual_timestamp = kf_timestamp;

	if (local_change_idx_opt.has_value()) {
		size_t local_change_idx = local_change_idx_opt.value();
		auto [ts, type] = historic_manager->get_local_change_info(keyframe_idx, local_change_idx);

		historic_manager->apply_local_changes_up_to(keyframe_idx, local_change_idx);

		historic_debugger_ui.local_changes_scroll_bar->blockSignals(true);
		historic_debugger_ui.local_changes_scroll_bar->setValue(static_cast<int>(local_change_idx + 1));
		historic_debugger_ui.local_changes_scroll_bar->blockSignals(false);

		historic_debugger_ui.local_display_label->setText(QString("%1 / %2 - %3").arg(local_change_idx + 1).arg(local_count).arg(QString::fromStdString(type)));
		actual_timestamp = ts;
	} else {
		historic_debugger_ui.local_changes_scroll_bar->blockSignals(true);
		historic_debugger_ui.local_changes_scroll_bar->setValue(0);
		historic_debugger_ui.local_changes_scroll_bar->blockSignals(false);
		historic_debugger_ui.local_display_label->setText(QString("0 / %1").arg(local_count));
	}

	double actual_seconds = static_cast<double>(actual_timestamp - t0) / 1e9;
	historic_debugger_ui.time_input->setText(QString::number(actual_seconds, 'f', 3));

	std::cout << "Time search completed" << std::endl;
}

void SpecificWorker::load_mission_in_debugger(int row) {
	if (!model) return;
	
	Mission m = model->getMission(row);
	std::string mission_name_std = m.name.toStdString();
	
	// Check if mission is completed before loading
	bool mission_completed = false;
	if (mission_graph && mission_row_to_node_id.count(row) > 0) {
		try {
			uint64_t mission_id = mission_row_to_node_id[row];
			auto mission_opt = mission_graph->get_node(mission_id);
			if (mission_opt.has_value()) {
				auto mission = mission_opt.value();
				auto status_attr = mission.attrs().find("status");
				if (status_attr != mission.attrs().end()) {
					try {
						std::string status = std::get<std::string>(status_attr->second.value());
						mission_completed = (status == "completed");
						if (!mission_completed) {
							QMessageBox::warning(&mission_controller_widget, "Warning",
								"Mission '" + QString::fromStdString(mission_name_std) + "' is not completed.\n\n" +
								"Only completed missions can be loaded in the debugger.");
							return;
						}
					} catch (const std::bad_variant_access& e) {
						std::cerr << "Error getting status value: " << e.what() << std::endl;
						mission_completed = false;
					}
				}
			}
		} catch (const std::exception& e) {
			std::cerr << "Error checking mission status: " << e.what() << std::endl;
			mission_completed = false;
		}
	} else {
		// If we can't check status, allow loading (mission_graph not ready or mission_id not mapped)
		mission_completed = true;
	}
	
	std::string most_recent_mission = "";
	
	// IMPORTANT: Give episodic_memory time to write the file (200ms delay)
	std::this_thread::sleep_for(std::chrono::milliseconds(200));
	
	std::string mission_name_safe = mission_name_std;
	std::replace(mission_name_safe.begin(), mission_name_safe.end(), ' ', '_');
	
	// Search paths (relative first, as they work from any location)
	std::vector<std::string> search_paths = {
		"../episodic_memory/recorded_missions",
		"./recorded_missions",
		"/home/robolab/robocomp/components/robocomp-insight/agents/episodic_memory/recorded_missions"
	};
	
	time_t most_recent_time = 0;
	std::cout << "Loading mission '" << mission_name_std << "' in debugger..." << std::endl;
	
	for (const auto& search_path : search_paths)
	{
		DIR* dir = opendir(search_path.c_str());
		if (dir != nullptr)
		{
			struct dirent* entry;
			
			while ((entry = readdir(dir)) != nullptr)
			{
				std::string filename = entry->d_name;
				
				// Match mission_name_ pattern
				if (filename.find("mission_" + mission_name_safe + "_") == 0 && filename.find(".txt") != std::string::npos)
				{
					std::string filepath = search_path + "/" + filename;
					struct stat file_stat;
					
					if (stat(filepath.c_str(), &file_stat) == 0)
					{
						if (file_stat.st_mtime > most_recent_time)
						{
							most_recent_time = file_stat.st_mtime;
							most_recent_mission = filepath;
						}
					}
				}
			}
			
			closedir(dir);
		}
	}
	
	if (!most_recent_mission.empty())
	{
		// Verify the file exists and can be read
		struct stat buffer;
		if (stat(most_recent_mission.c_str(), &buffer) == 0) {
			decoded_data.clear();
			load_mission_changes(most_recent_mission);
			std::cout << "✓ Mission loaded in debugger with " << historic_manager->get_keyframe_count() << " keyframes" << std::endl;
			
			// Show debugger window and bring to front
			if (windows.find("debugger") != windows.end())
			{
				windows.at("debugger").get()->show();
				windows.at("debugger").get()->raise();
				windows.at("debugger").get()->activateWindow();
			}
		} else {
			QMessageBox::warning(&mission_controller_widget, "Error", 
				"Mission file found but cannot be read:\n" +
				QString::fromStdString(most_recent_mission) + "\n\n" +
				"Check file permissions.");
		}
	}
	else
	{
		QMessageBox::warning(&mission_controller_widget, "Error", 
			"No mission file found for '" + QString::fromStdString(mission_name_std) + "'\n\n" +
			"Make sure episodic_memory has saved the mission.");
	}
}

// ===== METHODS FOR MISSION MANAGEMENT IN EPISODIC GRAPH =====

std::optional<uint64_t> SpecificWorker::insert_mission_node_episodic(const std::string &mission_name, int row, int priority, ControlType control_type) {
	try {
		// Generate unique mission name with timestamp and random number
		auto now = std::chrono::system_clock::now();
		auto time_t_now = std::chrono::system_clock::to_time_t(now);
		std::stringstream ss;
		ss << std::put_time(std::localtime(&time_t_now), "%d%m%Y_%H%M%S");
		std::string timestamp_str = ss.str();
		
		// Add random number for uniqueness
		std::random_device rd;
		std::mt19937 gen(rd());
		std::uniform_int_distribution<> dis(1000, 9999);
		int random_num = dis(gen);
		
		std::string unique_mission_name = mission_name + "-" + timestamp_str + "-" + std::to_string(random_num);
		
		// Replace spaces with underscores in mission name for file naming
		std::string mission_name_safe = mission_name;
		std::replace(mission_name_safe.begin(), mission_name_safe.end(), ' ', '_');
		
		// Generate filepath (absolute path)
		std::filesystem::path missions_dir = std::filesystem::current_path() / "recorded_missions";
		std::filesystem::create_directories(missions_dir);
		
		std::string filename = "mission_" + mission_name_safe + "_" + timestamp_str + ".txt";
		std::filesystem::path filepath = missions_dir / filename;
		std::string filepath_str = filepath.string();
		
		// Pre-create mission file (empty)
		std::ofstream mission_file(filepath_str, std::ios::app);
		if (!mission_file.is_open()) {
			std::cerr << "Failed to create mission file: " << filepath_str << std::endl;
			return std::nullopt;
		}
		mission_file.close();
		
		// Create mission node with unique name
		DSR::Node mission_node;
		mission_node.type("intention");
		mission_node.name(unique_mission_name);
		mission_node.agent_id(agent_id);
		
		// Add status attribute (initially "pending")
		DSR::Attribute status_attr;
		status_attr.value("pending");
		mission_node.attrs()["status"] = status_attr;
		
		// Add filepath attribute (absolute path where data will be saved)
		DSR::Attribute filepath_attr;
		filepath_attr.value(filepath_str);
		mission_node.attrs()["filepath"] = filepath_attr;
		
		// Add priority attribute (from dialog: 1-5)
		DSR::Attribute priority_attr;
		priority_attr.value(priority);
		mission_node.attrs()["priority"] = priority_attr;
		
		// Add elapsed_time attribute (initially 0.0)
		DSR::Attribute elapsed_time_attr;
		elapsed_time_attr.value(0.0f);
		mission_node.attrs()["elapsed_time"] = elapsed_time_attr;
		
		// === Calculate position for visualization ===
		// Get robot position (default to 0,0 if not found)
		float robot_pos_x = 0.0f;
		float robot_pos_y = 0.0f;
		try {
			auto robot_opt = mission_graph->get_node("robot");
			if (robot_opt.has_value()) {
				auto robot = robot_opt.value();
				// Try to get pos_x and pos_y attributes
				auto pos_x_it = robot.attrs().find("pos_x");
				auto pos_y_it = robot.attrs().find("pos_y");
				if (pos_x_it != robot.attrs().end()) {
					if (auto* pf = std::get_if<float>(&pos_x_it->second.value())) {
						robot_pos_x = *pf;
					}
				}
				if (pos_y_it != robot.attrs().end()) {
					if (auto* pf = std::get_if<float>(&pos_y_it->second.value())) {
						robot_pos_y = *pf;
					}
				}
			}
		} catch (const std::exception& e) {
			std::cerr << "Error getting robot position: " << e.what() << std::endl;
		}
		
		// Calculate mission position: arrange in rows of 3 missions
		float mission_pos_x = robot_pos_x + (missions_in_current_row * 300.0f);  // 300 units between missions
		float mission_pos_y = robot_pos_y + current_y_offset;  // Below robot (positive Y direction)
		
		// Add position attributes
		DSR::Attribute pos_x_attr;
		pos_x_attr.value(mission_pos_x);
		mission_node.attrs()["pos_x"] = pos_x_attr;
		
		DSR::Attribute pos_y_attr;
		pos_y_attr.value(mission_pos_y);
		mission_node.attrs()["pos_y"] = pos_y_attr;
		
		// Update layout counters
		missions_in_current_row++;
		if (missions_in_current_row >= 3) {
			missions_in_current_row = 0;
			current_y_offset += 100.0f;  // Move 100 units down for next row
		}
		
		auto mission_id_opt = mission_graph->insert_node(mission_node);
		
		if (mission_id_opt.has_value()) {
			uint64_t mission_id = mission_id_opt.value();
			mission_row_to_node_id[row] = mission_id;
		
		// Add has_intention edge from robot to mission
		try {
			auto robot_opt = mission_graph->get_node("robot");
			if (robot_opt.has_value()) {
				DSR::Edge has_intention_edge;
				has_intention_edge.from(robot_opt.value().id());
				has_intention_edge.to(mission_id);
				has_intention_edge.type("has_intention");
				mission_graph->insert_or_assign_edge(has_intention_edge);
			}
		} catch (const std::exception& e) {
			std::cerr << "Exception creating has_intention edge: " << e.what() << std::endl;
		}
			
			// Register the mission with the scheduler using the requested control type
			mission_scheduler.addMission(mission_id, priority, control_type);
			
			return mission_id;
		} else {
			std::cerr << "Failed to insert mission node: " << unique_mission_name << std::endl;
			return std::nullopt;
		}
	} catch (const std::exception& e) {
		std::cerr << "Exception inserting mission node: " << e.what() << std::endl;
		return std::nullopt;
	}
}

void SpecificWorker::update_mission_status_episodic(uint64_t mission_id, const std::string &status) {
	try {
		auto mission_opt = mission_graph->get_node(mission_id);
		if (!mission_opt.has_value()) {
			std::cerr << "[STATUS_UPDATE_ERROR] Mission node not found: " << mission_id << std::endl;
			return;
		}
		
		auto mission = mission_opt.value();
		
		// Verify CURRENT status BEFORE change
		DSR::Attribute status_attr;
		status_attr.value(status);
		mission.attrs()["status"] = status_attr;
		
		mission_graph->update_node(mission);
	} catch (const std::exception& e) {
		std::cerr << "[STATUS_UPDATE_EXCEPTION] Exception updating mission status: " << e.what() << std::endl;
	}
}

void SpecificWorker::create_mission_target_edge(uint64_t mission_id) {
	try {
		auto robot_opt = mission_graph->get_node("robot");
		if (!robot_opt.has_value()) {
			std::cerr << "Robot node not found in episodic graph" << std::endl;
			return;
		}
		
		DSR::Edge target_edge;
		target_edge.from(robot_opt.value().id());
		target_edge.to(mission_id);
		target_edge.type("TARGET");
		
		mission_graph->insert_or_assign_edge(target_edge);
		
	} catch (const std::exception& e) {
	}
}

void SpecificWorker::delete_active_target_edge() {
	auto robot_opt = G->get_node("robot");
	if (!robot_opt.has_value())
		return;
	for (const auto& target_edge : G->get_edges_by_type("TARGET"))
	{
		if (target_edge.from() == robot_opt.value().id())
			G->delete_edge(target_edge.from(), target_edge.to(), "TARGET");
	}
}

// Apunta el TARGET del mundo a un nodo por nombre; los concept_* lo leen para saber a quien
// seguir. Nombre vacio o nodo ausente: no se toca nada.
void SpecificWorker::set_dsr_target_edge(uint64_t to_id)
{
	auto from_opt = G->get_node("robot");
	auto to_opt   = G->get_node(to_id);
	if (!from_opt.has_value() || !to_opt.has_value())
	{
		std::cerr << "[TARGET] Falta el nodo " << (from_opt.has_value() ? std::to_string(to_id) : std::string("robot")) << std::endl;
		return;
	}

	// Solo un objetivo activo a la vez: se retira el anterior antes de poner el nuevo.
	delete_active_target_edge();
	DSR::Edge new_target_edge;
	new_target_edge.from(from_opt.value().id());
	new_target_edge.to(to_opt.value().id());
	new_target_edge.type("TARGET");
	G->insert_or_assign_edge(new_target_edge);
	std::cout << "[TARGET] robot -> " << to_opt.value().name() << std::endl;
}

void SpecificWorker::delete_mission_target_edge(uint64_t mission_id) {
	try {
		auto robot_opt = mission_graph->get_node("robot");
		if (!robot_opt.has_value()) {
			std::cerr << "Robot node not found in episodic graph" << std::endl;
			return;
		}
		
		
		// Count TARGET edges BEFORE deletion
		auto all_target_edges_before = mission_graph->get_edges_by_type("TARGET");
		int target_count_before = 0;
		for (const auto& edge : all_target_edges_before) {
			if (edge.from() == robot_opt.value().id() && edge.to() == mission_id) {
				target_count_before++;
			}
		}
		
		mission_graph->delete_edge(robot_opt.value().id(), mission_id, "TARGET");
		
		// Count TARGET edges AFTER deletion
		auto all_target_edges_after = mission_graph->get_edges_by_type("TARGET");
		int target_count_after = 0;
		for (const auto& edge : all_target_edges_after) {
			if (edge.from() == robot_opt.value().id() && edge.to() == mission_id) {
				target_count_after++;
			}
		}
		
		if (target_count_after == 0) {
		} else {
		}
		
	} catch (const std::exception& e) {
	}
}

// ===== AUTOPILOT HELPER METHODS - FACTORIZED =====

void SpecificWorker::create_or_check_follow_person_mission()
{
	// Only proceed if we're not already waiting for affordance
	if (waiting_mission_row >= 0) {
		return;
	}

	// Check if follow_person mission already exists and is PENDING (not completed/stopped)
	for (int i = 0; i < model->rowCount(); i++)
	{
		Mission m = model->getMission(i);
		if (m.type == "follow_person" && m.status != MissionStatus::COMPLETED)
			return;
	}

	// Generate unique name for each fallback (attempt counting)
	static int fallback_attempt_count = 1;
	QString customName = QString("follow_person_attempt_%1").arg(fallback_attempt_count++);
	QString missionType = "follow_person";
	int priority_value = 4;  // Por debajo de la investigación de la causa, por encima de las fotos

	Mission newMission{customName, missionType, 0.0f, MissionStatus::IDLE, priority_value};
	int row = model->rowCount();
	model->addMission(newMission);

	// Insert mission node in episodic graph
	auto mission_id_opt = insert_mission_node_episodic(customName.toStdString(), row, priority_value, ControlType::AUTONOMOUS);

	if (mission_id_opt.has_value())
	{
		waiting_mission_row = row;
		waiting_mission_id = mission_id_opt.value();
	}
	else
	{
		std::cerr << "[FALLBACK_ERROR] ✗ Failed to insert mission node" << std::endl;
	}
}

void SpecificWorker::create_search_problem_cause_mission()
{
	// Check if a "Search Problem Cause" mission already exists and is PENDING
	for (int i = 0; i < model->rowCount(); i++)
	{
		Mission m = model->getMission(i);
		if (m.type == "Search Problem Cause" && m.status != MissionStatus::COMPLETED) {
			return;
		}

	}

	// Create a new "Search Problem Cause" mission with unique name
	static int search_attempt_count = 1;
	QString customName = QString("search_cause_attempt_%1").arg(search_attempt_count++);
	QString missionType = "Search Problem Cause";
	int priority_value = 5; // Critical priority for this mission

	// Create the mission and add it to the model
	Mission newMission{customName, missionType, 0.0f, MissionStatus::IDLE, priority_value};
	int row = model->rowCount();
	model->addMission(newMission);

	// Insert the mission node into the episodic graph
	auto mission_id_opt = insert_mission_node_episodic(customName.toStdString(), row, priority_value, ControlType::AUTONOMOUS);
	if (!mission_id_opt.has_value()) {
		std::cerr << "[SEARCH_CAUSE_ERROR] Failed to insert mission node" << std::endl;
		return;
	}

	std::cout << "[AUTOPILOT] Search Problem Cause mission created" << std::endl;
}

void SpecificWorker::create_take_photos_missions()
{
	// Una sola tanda de fotos por cadena: con el concepto aun en el DSR, el monitor la volveria a crear
	// en cuanto terminase.
	if (photos_done)
		return;

	// Una mision por afordance de fotos sin mision pendiente, atada a ella desde su creacion
	for (const auto& affordance : find_affordances_for_mission("Take Photos"))
	{
		if (affordance_busy(affordance.id()))
			continue;
		// Flujo continuo: photos_done se rearma en cada pasada; el mismo concepto no se fotografia otra vez
		if (autopilot_continuous && affordance_photographed(affordance.id()))
			continue;

		static int take_photos_attempt_count = 1;
		QString customName = QString("take_photos_attempt_%1").arg(take_photos_attempt_count++);
		QString missionType = "Take Photos";
		int priority_value = 2; // La última de la cadena: sólo cuando follow_person haya terminado

		Mission newMission{customName, missionType, 0.0f, MissionStatus::IDLE, priority_value};
		int row = model->rowCount();
		model->addMission(newMission);

		auto mission_id_opt = insert_mission_node_episodic(customName.toStdString(), row, priority_value, ControlType::AUTONOMOUS);
		if (!mission_id_opt.has_value()) {
			std::cerr << "[TAKE_PHOTOS_ERROR] Failed to insert mission node" << std::endl;
			continue;
		}
		mission_affordance[mission_id_opt.value()] = affordance.id();
		std::cout << "[AUTOPILOT] Take Photos mission created for affordance " << affordance.name() << std::endl;
	}
}

bool SpecificWorker::unexplained_node_exists() const
{
	if (!G) {
		return false;
	}

	// UNEXPLAINED_INTENTION_NAME in agents/semantic/src/ontology_mapping.py
	auto unexplained_opt = G->get_node("unexplained");
	return unexplained_opt.has_value();
}

bool SpecificWorker::bottle_rt_exists() const
{
	if (!G) {
		return false;
	}

	auto robot_opt = G->get_node("robot");
	auto bottle_opt = G->get_node("bottle");
	if (!robot_opt.has_value() || !bottle_opt.has_value()) {
		return false;
	}

	auto rt_edges = G->get_edges_by_type("RT");
	for (const auto& edge : rt_edges) {
		if (edge.from() == robot_opt.value().id() && edge.to() == bottle_opt.value().id()) {
			return true;
		}
	}
	return false;
}

void SpecificWorker::end_autopilot_pass(const std::string &reason)
{
	if (!autopilot_continuous)
	{
		std::cout << "[AUTOPILOT] Pass finished (" << reason << ")." << std::endl;
		disable_autopilot_and_reset();
		return;
	}
	// Continuo: se rearma la cadena y se espera a que la persona se aleje
	std::cout << "[AUTOPILOT] Pass finished (" << reason << "); continuo: esperando a que la persona se aleje." << std::endl;
	photos_done = false;
	unexplained_seen_at.reset();
	departure_since.reset();
	departure_lost_since.reset();
}

bool SpecificWorker::affordance_photographed(uint64_t affordance_id) const
{
	for (const auto& [mission_id, bound_id] : mission_affordance)
	{
		if (bound_id != affordance_id)
			continue;
		for (const auto& [row, id] : mission_row_to_node_id)
			if (id == mission_id && model->getMission(row).type == "Take Photos"
			    && model->getMission(row).status == MissionStatus::COMPLETED)
				return true;
	}
	return false;
}

void SpecificWorker::monitor_person_departure()
{
	// Solo sin nada en marcha ni pendiente: las fotos y la busqueda de la causa tienen prioridad
	auto reset = [this] { departure_since.reset(); departure_lost_since.reset(); };
	// Verla en cualquier momento (tambien durante una mision) rearma los reintentos por perdida
	if (auto person = G->get_node("person"); person.has_value())
		if (auto att = person->attrs().find("perceived"); att != person->attrs().end())
			if (auto v = std::get_if<bool>(&att->second.value()); v && *v)
			{
				departure_lost_count = 0;
				departure_lost_exhausted_warned = false;
			}
	if (active_mission_row >= 0 || waiting_mission_row >= 0 || handshake_waiting_mission_id != 0
	    || mission_scheduler.getActiveMissionId() != 0 || (unexplained_node_exists() && !concept_known()))
		return reset();
	for (int i = 0; i < model->rowCount(); i++)
		if (model->getMission(i).status != MissionStatus::COMPLETED)
			return reset();

	// Distancia robot -> persona de su RT, solo si concept_person la ve (no la memoria)
	auto robot_opt = G->get_node("robot");
	auto person_opt = G->get_node("person");
	if (!robot_opt.has_value() || !person_opt.has_value() || !rt_api)
		return reset();
	const auto now = std::chrono::steady_clock::now();
	bool perceived = true;
	if (auto att = person_opt->attrs().find("perceived"); att != person_opt->attrs().end())
		try { perceived = std::get<bool>(att->second.value()); } catch (const std::bad_variant_access &) {}
	// Fuera de la vista tambien es irse (p. ej. pasa junto al robot parado): el follow_person nuevo la busca
	if (!perceived)
	{
		departure_since.reset();
		// Tope de misiones seguidas por perdida: despues, quieto hasta que reaparezca
		if (departure_lost_count >= departure_lost_retries)
		{
			if (!departure_lost_exhausted_warned)
				std::cout << "[AUTOPILOT] " << departure_lost_count << " busquedas sin encontrarla: se espera a que reaparezca." << std::endl;
			departure_lost_exhausted_warned = true;
			return;
		}
		if (!departure_lost_since.has_value())
			departure_lost_since = now;
		if (std::chrono::duration<double>(now - *departure_lost_since).count() < departure_lost_seconds)
			return;
		std::cout << "[AUTOPILOT] Persona fuera de la vista " << departure_lost_seconds << " s: nuevo follow_person para buscarla (intento "
		          << departure_lost_count + 1 << "/" << departure_lost_retries << ")." << std::endl;
		departure_lost_since.reset();
		++departure_lost_count;
		create_or_check_follow_person_mission();
		return;
	}
	departure_lost_since.reset();
	auto t_opt = rt_api->get_translation(robot_opt.value(), person_opt->id());
	if (!t_opt.has_value())
		return reset();
	const double d = std::hypot(t_opt->x(), t_opt->y());
	if (d < 1e-3 || d <= departure_distance)   // ceros: ausencia de dato
		return reset();

	if (!departure_since.has_value())
		departure_since = now;
	if (std::chrono::duration<double>(now - *departure_since).count() < departure_seconds)
		return;
	std::cout << "[AUTOPILOT] La persona se aleja (" << d << " m): nuevo follow_person." << std::endl;
	departure_since.reset();
	create_or_check_follow_person_mission();
}

void SpecificWorker::disable_autopilot_and_reset()
{
	autopilot_enabled = false;
	mission_scheduler.setAutopilotEnabled(false);
	follow_person_active = false;
	last_aff_interacting_state = false;
	unexplained_seen_at.reset();
	handshake_waiting_mission_id = 0;
	waiting_mission_row = -1;
	waiting_mission_id = 0;

	mission_controller_ui.autopilot_toggle_button->setText("OFF");
	mission_controller_ui.autopilot_toggle_button->setStyleSheet(
		"QPushButton {"
		"    background-color: #f44336;"
		"    color: white;"
		"    border: none;"
		"    border-radius: 5px;"
		"    padding: 8px 16px;"
		"    font-weight: bold;"
		"}"
		"QPushButton:hover {"
		"    background-color: #da190b;"
		"}"
		"QPushButton:pressed {"
		"    background-color: #c91c00;"
		"}"
	);
	std::cout << "[AUTOPILOT] Autopilot mode DISABLED" << std::endl;
}

void SpecificWorker::check_affordance_and_complete_handshake()
{
	// Check if episodic_memory completed the handshake with our mission
	// EM sets: initialization_started=true (Phase 1), then recording=true (Phase 2)
	
	uint64_t active_id = mission_scheduler.getActiveMissionId();
	if (active_id == 0)
		return;
	
	// Look for the mission in the WORK GRAPH (G, shared with EM via DSR updates)
	auto mission_opt = mission_graph->get_node(active_id);
	if (!mission_opt.has_value()) {
		return;
	}
	
	auto mission = mission_opt.value();
	
	// Check handshake phases using attrs().find()
	bool initialization_started = false;
	bool recording = false;
	
	auto init_iter = mission.attrs().find("initialization_started");
	if (init_iter != mission.attrs().end()) {
		try {
			initialization_started = std::get<bool>(init_iter->second.value());
		} catch (const std::bad_variant_access& e) {
			// Type mismatch, attribute exists but isn't bool
		}
	}
	
	auto rec_iter = mission.attrs().find("recording");
	if (rec_iter != mission.attrs().end()) {
		try {
			recording = std::get<bool>(rec_iter->second.value());
		} catch (const std::bad_variant_access& e) {
			// Type mismatch, attribute exists but isn't bool
		}
	}
	
	// Both phases must be true for handshake to complete
	if (initialization_started && recording) {
		std::cout << "[HANDSHAKE] ✓ Handshake complete! (init_started=" << initialization_started 
				  << ", recording=" << recording << ")" << std::endl;
		mission_scheduler.setAffordanceReady(active_id, true);
		return;
	}
	
	// Log progress if at least one phase started
	if (initialization_started || recording) {
		std::cout << "[HANDSHAKE] Phase 1: " << (initialization_started ? "✓" : "✗") 
				  << " | Phase 2: " << (recording ? "✓" : "✗") << std::endl;
	}
}

void SpecificWorker::monitor_mission_execution_state()
{
	// Get the currently active mission ID from the scheduler
	uint64_t active_id = mission_scheduler.getActiveMissionId();
	if (active_id == 0) return;

	std::string active_type = get_mission_type_from_id(active_id);

	// A change the semantic agent cannot explain closes follow_person and opens the search, once the
	// recording holds loss_recording_seconds after it: the robot's stop and what it perceives next (an
	// occluded bottle is seen again 1.7-2.5 s later). Se para (no se completa), como antes del merge:
	// el scheduler la reanuda tras la busqueda; con el concepto ya creado no se vuelve a cerrar.
	if (active_type == "follow_person" && unexplained_node_exists() && !concept_known()) {
		const auto now = std::chrono::steady_clock::now();
		if (!unexplained_seen_at.has_value()) {
			unexplained_seen_at = now;
			std::cout << "[AUTOPILOT] Unexplained change during follow_person: closing it in "
					  << loss_recording_seconds << " s." << std::endl;
		}
		if (std::chrono::duration<double>(now - *unexplained_seen_at).count() >= loss_recording_seconds) {
			std::cout << "[AUTOPILOT] Closing follow_person and starting the search." << std::endl;
			create_search_problem_cause_mission();
			stop_active_mission();
		}
		return;
	}

	// Semantic crea el concepto y su afordance de fotos al resolver la causa, justo antes de
	// borrar "unexplained": una take_photos por afordance.
	const bool known = concept_known();
	if (known)
		create_take_photos_missions();

	// "Search Problem Cause" covers the full investigation: it ends when the semantic agent has
	// stored the verdict and resolved the case it opened (it deletes "unexplained"), or once
	// the concept (and its generated agent) exist in the photo chain.
	const bool case_resolved = unexplained_seen_at.has_value() && !unexplained_node_exists();
	if (active_type == "Search Problem Cause" && (known || case_resolved))
	{
		std::cout << "[CIERRE] causa=busqueda resuelta (concepto=" << known << ", caso cerrado=" << case_resolved
		          << ") id=" << active_id << std::endl;
		mission_scheduler.requestMissionCompletion(active_id);
	}

	// Only monitor if the active mission is of type "follow_person" or "Take Photos"
	if (active_type != "follow_person" && active_type != "Take Photos") return;

	auto affordance_opt = affordance_of_mission(active_id);
	if (!affordance_opt.has_value()) return;

	auto affordance = affordance_opt.value();
	auto aff_iter = affordance.attrs().find("aff_interacting");
	if (aff_iter == affordance.attrs().end()) return;

	try {
		bool current_state = std::get<bool>(aff_iter->second.value());

		// Losing the bottle also turns follow_me off (semantic), maybe before the "unexplained" node
		// appears: that ends follow_person through the unexplained case, not here.
		// Con el concepto ya creado la botella sigue en el suelo: el true->false es el final de la mision.
		const bool bottle_lost = active_type == "follow_person" && !bottle_rt_exists() && !known;

		// Detect change from true to false - mission complete
		if (last_aff_interacting_state && !current_state && !bottle_lost) {
			std::cout << "[CIERRE] causa=afordance " << affordance.name() << " (" << affordance.id()
			          << ") paso a aff_interacting=false, mision " << active_type << " id=" << active_id << std::endl;

			// Signal mission completion to scheduler
			mission_scheduler.requestMissionCompletion(active_id);
			if (active_type == "follow_person") follow_person_active = false;
		}

		// Update tracking state
		last_aff_interacting_state = current_state;

	} catch (const std::bad_variant_access& e) {
		std::cerr << "[SCHEDULER] Error reading aff_interacting: " << e.what() << std::endl;
	}
}

void SpecificWorker::stop_active_mission() {
	if (active_mission_row < 0) return;

	uint64_t mission_id = mission_row_to_node_id[active_mission_row];
	std::cout << "[CIERRE] parada (no completada): " << get_mission_type_from_id(mission_id) << " id=" << mission_id << std::endl;

	// Update mission time status and UI
	if (mission_timing_active) {
		auto now = std::chrono::steady_clock::now();
		auto elapsed = std::chrono::duration<float>(now - mission_start_time).count();
		mission_accumulated_time += elapsed;
		mission_timing_active = false;
	}

	model->setMissionStatus(active_mission_row, MissionStatus::STOPPED);
	model->setMissionElapsedTime(active_mission_row, mission_accumulated_time);

	// Update scheduler and graph
	mission_scheduler.stopMission(mission_id);
	update_mission_status_episodic(mission_id, "stopped");
	delete_mission_target_edge(mission_id);

	try {
		auto mission_opt = mission_graph->get_node(mission_id);
		if (mission_opt.has_value()) {
			auto mission = mission_opt.value();
			DSR::Attribute elapsed_attr;
			elapsed_attr.value(mission_accumulated_time);
			mission.attrs()["elapsed_time"] = elapsed_attr;
			mission_graph->update_node(mission);
		}
	} catch (const std::exception& e) {
		std::cerr << "[STOP_MISSION_ERROR] Error updating mission node: " << e.what() << std::endl;
	}

	// Reset active mission tracking
	active_mission_row = -1;
	follow_person_active = false;
	last_aff_interacting_state = false;
	on_stopMission_clicked(mission_id);
}


void SpecificWorker::check_recording_handshake()
{
	// Only if waiting for handshake
	if (handshake_waiting_mission_id == 0) {
		return;
	}
	
	// Try to verify handshake completion by checking mission attributes in work graph
	try {
		auto mission_opt = mission_graph->get_node(handshake_waiting_mission_id);
		if (mission_opt.has_value()) {
			auto mission = mission_opt.value();
			
			// Phase 1: Check if episodic_memory detected TARGET and began initialization
			auto init_started_iter = mission.attrs().find("initialization_started");
			bool init_started = false;
			if (init_started_iter != mission.attrs().end()) {
				try {
					init_started = std::get<bool>(init_started_iter->second.value());
				} catch (const std::bad_variant_access& e) {
					// Type mismatch, attribute exists but isn't bool
				}
			}
			
			// Phase 2: Check if episodic_memory completed initialization and is RECORDING
			auto recording_iter = mission.attrs().find("recording");
			bool recording = false;
			if (recording_iter != mission.attrs().end()) {
				try {
					recording = std::get<bool>(recording_iter->second.value());
				} catch (const std::bad_variant_access& e) {
					// Type mismatch, attribute exists but isn't bool
				}
			}
			
			// Both phases must be complete for handshake success
			if (init_started && recording) {
				// ✓ Handshake successful: episodic_memory detected TARGET and completed initialization
				std::cout << "[HANDSHAKE] ✓ Phase-1: initialization_started=true" << std::endl;
				std::cout << "[HANDSHAKE] ✓ Phase-2: recording=true (episodic_memory ready)" << std::endl;

				// Only follow_person/Take Photos have a TARGET->has_intention->affordance chain to
				// activate. Other missions (e.g. Search Problem Cause) have none - their handshake
				// is complete as soon as episodic_memory confirms both phases.
				std::string mission_type = get_mission_type_from_id(handshake_waiting_mission_id);
				bool needs_affordance = (mission_type == "follow_person" || mission_type == "Take Photos");

				if (needs_affordance && !on_startMission_clicked(handshake_waiting_mission_id)) {
					// Affordance not created yet by its owning agent (race with its own state
					// machine). Don't consume the handshake: retry on the next compute cycle.
					std::cout << "[HANDSHAKE] Waiting for affordance node to exist, will retry..." << std::endl;
					return;
				}

				// Signal scheduler that affordance is ready (completes handshake)
				std::cout << "[HANDSHAKE_SUCCESS] Both phases complete! Notifying scheduler that mission "
				          << handshake_waiting_mission_id << " is ready." << std::endl;
				mission_scheduler.setAffordanceReady(handshake_waiting_mission_id, true);

				// Reset handshake state
				handshake_waiting_mission_id = 0;

				return;
			}
			
			// Log progress for debugging
			if (init_started && !recording) {
				std::cout << "[HANDSHAKE] Phase-1 OK, Phase-2 in progress..." << std::endl;
			} else if (!init_started) {
				std::cout << "[HANDSHAKE] Waiting for Phase-1 (initialization_started)..." << std::endl;
			}
			
			// If both phases not complete and not timeout yet, keep waiting (next compute cycle)
			
			return;  // Found node, proceeding normally
		}
	} catch (const std::exception& e) {
		std::cerr << "[HANDSHAKE_ERROR] Exception checking node: " << e.what() << std::endl;
	}
	
	// If mission node not found in work graph, it might be only in episodic graph
	// EM still completes its handshake (we see the logs), so assume success after a delay
	// This is a fallback: don't block missions just because of missing graph synchronization
	static std::map<uint64_t, int> handshake_wait_cycles;
	handshake_wait_cycles[handshake_waiting_mission_id]++;
	
	const int MAX_WAIT_CYCLES = 50;  // ~500ms at 100Hz
	if (handshake_wait_cycles[handshake_waiting_mission_id] > MAX_WAIT_CYCLES) {
		// Timeout: assume handshake completed (EM logs show it did)
		std::cout << "[HANDSHAKE] Node not in work graph, but assuming handshake complete. Proceeding." << std::endl;
		on_startMission_clicked(handshake_waiting_mission_id);
		handshake_wait_cycles.erase(handshake_waiting_mission_id);
		handshake_waiting_mission_id = 0;
	}
}

// Helper: Get mission type string ("Follow Person", "Search Problem Cause") from mission ID
std::string SpecificWorker::get_mission_type_from_id(uint64_t mission_id) const
{
	// Reverse lookup: find row from mission_id
	for (const auto& [row, id] : mission_row_to_node_id) {
		if (id == mission_id) {
			// Found the row, get mission type from model
			Mission mission = model->getMission(row);
			return mission.type.toStdString();  // Convert QString to std::string
		}
	}
	return "";  // Not found
}

// NOTE: Old autopilot state machine methods (_step, _select_next, _activate, _on_complete) have been
// integrated into MissionScheduler. The orchestration is now handled by the scheduler's internal state
// machine, and SpecificWorker simply processes events via handle_scheduler_event().

