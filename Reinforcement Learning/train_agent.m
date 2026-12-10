% plantModelFi = 1;            
% useHeading = 1;              
% initialGainsMultiplier = 15;

%%

evalin('base', 'clear eval_scenario_idx');

%path = "SAC_RL_env/Inner Loop and Plant Model/High-FidelityModel/";
path = "SAC_RL_env/";

load_system("SAC_RL_env");

if get_param(strcat(path, "pos_agente To File"), 'Commented') == "off"
    set_param(strcat(path, "pos_agente To File"), 'Commented', 'on');
end
if get_param(strcat(path, "rays_curr To File"), 'Commented') == "off"
    set_param(strcat(path, "rays_curr To File"), 'Commented', 'on');
end
% if get_param(strcat(path, "sim_vel_des From Workspace"), 'Commented') == "off"
%     set_param(strcat(path, "sim_vel_des From Workspace"), 'Commented', 'on');
% end

displayBlks = find_system(path,'SearchDepth',1,'IncludeCommented', 'on','BlockType','Display');

for k = 1:length(displayBlks)
   set_param(displayBlks{k}, 'Commented','on');
end

save_system('SAC_RL_env')

%%

Ts = 0.1; % Tempo di campionamento (10 Hz)
rng(1);
assignin('base', 'Ts', Ts);

[obsInfo, actInfo, numObs, numAct, actLimit] = get_obsInfo_actInfo();

resumeTraining = false;

if ~resumeTraining
    agent = get_RL_agent(obsInfo, actInfo, numObs, numAct, actLimit, Ts);
else
    agent_name = 'saved_agent'; % in genere agent, certe volte è saved_agent
    trainStats_name = "savedAgentResult"; % in genere trainStats, certe volte è savedAgentResult
    agent_path = 'agenti_salvati_v2_lv2_v1/Agent200.mat'; 
    agent = load(agent_path, agent_name);
    agent = getfield(agent,agent_name);
    %agent = getfield(trainStats,agent_name);
    trainStats = load(agent_path, trainStats_name);
    trainStats = getfield(trainStats,trainStats_name);
end
%%
% 
% agent.AgentOptions.ActorOptimizerOptions.LearnRate = 5e-5;
% [agent.AgentOptions.CriticOptimizerOptions.LearnRate] = deal(1e-4);

num_workers = 8;

env = get_RL_env(obsInfo, actInfo, actLimit, 'train_scenarios_L1.mat', "validation_scenarios_L1.mat", true, fullfile(pwd, 'registro_morti.txt'));

useParallel = true;

if useParallel
    delete(gcp('nocreate'))
    cluster = parcluster('local');
    cluster.NumWorkers = num_workers;
    pool = parpool(cluster, num_workers);
end

%% Training

saveAgentFrequency = 100;

trainOpts = rlTrainingOptions(...
    'MaxEpisodes', 5000, ...
    'MaxStepsPerEpisode', 3000, ... % ori era 1000
    'ScoreAveragingWindowLength', 50, ...
    'StopTrainingCriteria', 'AverageReward', ...
    'StopTrainingValue', 10000, ... % Determine this based on your reward scaling
    'SimulationStorageType', "none", ...
    'SaveFileVersion', "-v7.3", ...
    'SaveAgentCriteria', 'EpisodeFrequency', ...
    'SaveAgentValue', saveAgentFrequency, ...
    'SaveAgentDirectory', fullfile(pwd, 'agenti_salvati') ...
);
if useParallel
    trainOpts.UseParallel = true;
    trainOpts.ParallelizationOptions.Mode = "async";
end

% 300
evalOpts = rlCustomEvaluator_fun(@evaluationFcn, ...
    "EvaluationFrequency", saveAgentFrequency);

logging = true; 
logPath = fullfile(pwd, 'registro_morti.txt');
assignin('base', 'logging', logging);
logPath_padded = sprintf('%-250s', logPath);
assignin('base', 'logPath_num', double(logPath_padded));
fileID = fopen(logPath, 'w');
if fileID ~= -1
    % Scriviamo un'intestazione pulita per l'inizio del training
    fprintf(fileID, '========================================================\n');
    fprintf(fileID, 'INIZIO NUOVO ADDESTRAMENTO: %s\n', char(datetime('now')));
    fprintf(fileID, '========================================================\n');
    fprintf(fileID, 'Ep (Worker) | Step | Reward Totale | Motivo Terminazione\n');
    fprintf(fileID, '--------------------------------------------------------\n');
    fclose(fileID);
    disp('File di log inizializzato con successo.');
else
    error('Impossibile creare il file di log. Controlla i permessi della cartella.');
end
logPath_valid = fullfile(pwd, 'registro_morti_validation.txt');
fileID = fopen(logPath_valid, 'w');
if fileID ~= -1
    % Scriviamo un'intestazione pulita per l'inizio del training
    fprintf(fileID, '========================================================\n');
    fprintf(fileID, 'INIZIO NUOVO ADDESTRAMENTO: %s\n', char(datetime('now')));
    fprintf(fileID, '========================================================\n');
    fclose(fileID);
    disp('File di validation log inizializzato con successo.');
else
    error('Impossibile creare il file di validation log. Controlla i permessi della cartella.');
end

%env.UseFastRestart = 'on';

%load('deen_network.mat', 'deen_net');

if ~resumeTraining
    trainStats = train(agent, env, trainOpts, "Evaluator", evalOpts);
else
    trainStats = train(agent, env, trainStats);
end

%% Salva agente

agent.UseExplorationPolicy = 0;
save('trained_agent.mat', 'agent', 'trainStats');