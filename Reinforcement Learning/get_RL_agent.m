function agent = get_RL_agent(obsInfo, actInfo, numObs, numAct, actLimit, Ts)
    %% 1. DEFINIZIONE DELLE RETI NEURALI
    % Dimensioni dei layer nascosti
    hiddenLayerSize = 128; %256
    
    % --- CRITIC NETWORKS (Q-Values: [Obs, Act] -> Q) ---
    criticNetwork = [
        featureInputLayer(numObs, 'Normalization', 'none', 'Name', 'observation')
        fullyConnectedLayer(hiddenLayerSize, 'Name', 'CriticStateFC1')
        reluLayer('Name', 'CriticRelu1')
        fullyConnectedLayer(hiddenLayerSize, 'Name', 'CriticStateFC2')
        ];
    
    actionPath = [
        featureInputLayer(numAct, 'Normalization', 'none', 'Name', 'action')
        fullyConnectedLayer(hiddenLayerSize, 'Name', 'CriticActionFC1')
        ];
    
    criticCommonPath = [
        concatenationLayer(1, 2, 'Name', 'CriticCommonConcat')
        reluLayer('Name', 'CriticCommonRelu1')
        fullyConnectedLayer(hiddenLayerSize, 'Name', 'CriticCommonFC1')
        reluLayer('Name', 'CriticCommonRelu2')
        fullyConnectedLayer(1, 'Name', 'QValue')
        ];
    
    criticNetwork = layerGraph(criticNetwork);
    criticNetwork = addLayers(criticNetwork, actionPath);
    criticNetwork = addLayers(criticNetwork, criticCommonPath);
    
    criticNetwork = connectLayers(criticNetwork, 'CriticStateFC2/out', 'CriticCommonConcat/in1');
    criticNetwork = connectLayers(criticNetwork, 'CriticActionFC1/out', 'CriticCommonConcat/in2');
    
    % Inizializza due Critic identici
    % prec 5e-3
    criticOptions = rlOptimizerOptions('LearnRate', 5e-4, 'GradientThreshold', 10, 'L2RegularizationFactor', 1e-4);
    critic1 = rlQValueFunction(dlnetwork(criticNetwork), obsInfo, actInfo, ...
        'ObservationInputNames', 'observation', 'ActionInputNames', 'action');
    critic2 = rlQValueFunction(dlnetwork(criticNetwork), obsInfo, actInfo, ...
        'ObservationInputNames', 'observation', 'ActionInputNames', 'action');
    
    % --- ACTOR NETWORK (Policy: Obs -> Action Mean & Std) ---
    % SAC utilizza una policy gaussiana, quindi l'attore deve fornire media e deviazione standard
    actorNetwork = [
        featureInputLayer(numObs, 'Normalization', 'none', 'Name', 'observation')
        fullyConnectedLayer(hiddenLayerSize, 'Name', 'ActorFC1')
        reluLayer('Name', 'ActorRelu1')
        fullyConnectedLayer(hiddenLayerSize, 'Name', 'ActorFC2')
        reluLayer('Name', 'ActorRelu2')
        ];
    
    % Ramo della Media (Mean)
    meanPath = [
        fullyConnectedLayer(numAct, 'Name', 'MeanFC')
        ];
    
    % Ramo della Deviazione Standard (StdDev) - Valori positivi (Softplus)
    stdPath = [
        fullyConnectedLayer(numAct, 'Name', 'StdFC')
        softplusLayer('Name', 'StdSoftplus') 
        ];
    
    actorGraph = layerGraph(actorNetwork);
    actorGraph = addLayers(actorGraph, meanPath);
    actorGraph = addLayers(actorGraph, stdPath);
    
    actorGraph = connectLayers(actorGraph, 'ActorRelu2', 'MeanFC/in');
    actorGraph = connectLayers(actorGraph, 'ActorRelu2', 'StdFC/in');

    actorDLNet = dlnetwork(actorGraph);
    
    % Inizializza a zero bias dell'ultimo layer della media, e a rumore
    % gaussiano di piccola entità i pesi
    % Ottenere i parametri della rete
    pars = actorDLNet.Learnables;

    % MeanFC: tiny random weights (1e-3) + zero bias
    % Trova gli indici dei parametri di MeanFC2
    meanWIdx = find(contains(pars.Layer, "MeanFC") & contains(pars.Parameter, "Weights"));
    meanBIdx = find(contains(pars.Layer, "MeanFC") & contains(pars.Parameter, "Bias"));
    % Inizializza bias a zero e i pesi a piccoli valori casuali
    pars.Value{meanWIdx} = dlarray(1e-3 * randn(size(pars.Value{meanWIdx}), 'single'));
    pars.Value{meanBIdx} = dlarray(zeros(size(pars.Value{meanBIdx}), 'single'));
    
   % StdFC: slight negative bias so initial std is softplus(-1.0)~0.31 (instead of ~0.69)
   % and consequentially initial exploration samples smooth ~2 m deviations
   % rather than violent +-7.5 m swings
    stdBIdx = find(contains(pars.Layer, "StdFC") & contains(pars.Parameter, "Bias"));
    pars.Value{stdBIdx} = dlarray(-1.0 * ones(size(pars.Value{stdBIdx}), 'single'));
    
    % Aggiornare la rete con i nuovi parametri
    actorDLNet.Learnables = pars;

    % prec 1e-4; prec 1e-3
    actorOptions = rlOptimizerOptions('LearnRate', 1e-4, 'GradientThreshold', 10, 'L2RegularizationFactor', 1e-4);
    actor = rlContinuousGaussianActor(actorDLNet, obsInfo, actInfo, ...
        'ObservationInputNames', 'observation', ...
        'ActionMeanOutputNames', 'MeanFC', ...
        'ActionStandardDeviationOutputNames', 'StdSoftplus');
    
    disp('✅ Reti critics e actor create con successo');
    
    %% 2. CREAZIONE DELL'AGENTE SAC
    % Opzioni specifiche dell'agente

    entropyOptions = rl.option.EntropyWeightOptions(...
        'EntropyWeight', 0.2, ...
        'LearnRate', 3e-4, ...
        'TargetEntropy', -numAct, ...
        'Algorithm', 'adam');

    % entropyOptions = rl.option.EntropyWeightOptions(...
    %     'EntropyWeight', 0.005, ...
    %     'LearnRate', 1e-12, ...
    %     'Algorithm', 'adam');
    
    agentOpts = rlSACAgentOptions(...
    'SampleTime', Ts, ...
    'DiscountFactor', 0.99, ...
    'TargetSmoothFactor', 1e-2, ... %5e-3
    'ExperienceBufferLength', 1e6, ...
    'MiniBatchSize', 256, ...
    'EntropyWeightOptions', entropyOptions, ...
    'NumStepsToLookAhead', 1); % Standard per SAC

    % Assegnazione degli ottimizzatori all'interno delle opzioni
    agentOpts.CriticOptimizerOptions = criticOptions;
    agentOpts.ActorOptimizerOptions = actorOptions;
    
    % Creazione dell'agente
    agent = rlSACAgent(actor, [critic1, critic2], agentOpts);
    
    disp('✅ Agente RL SAC creato con successo!');
end