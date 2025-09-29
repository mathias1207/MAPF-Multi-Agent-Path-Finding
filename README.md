# Multi-Agent Path Finding (MAPF) Project

## 📋 Description

Ce projet implémente plusieurs algorithmes de planification de chemins multi-agents (MAPF) dans le cadre du cours "Introduction to AI". Le projet comprend l'implémentation et la comparaison de différents solveurs MAPF.

## 🎯 Algorithmes Implémentés

### 1. **Independent Planning**
- Planification indépendante pour chaque agent
- Rapide mais génère des collisions
- Fichier: `independent.py`

### 2. **Prioritized Planning**
- Planification séquentielle avec priorités
- Évite les collisions via des contraintes
- Fichiers: `prioritized.py`, `single_agent_planner.py`

### 3. **Conflict-Based Search (CBS)**
- Algorithme optimal et complet
- Recherche dans l'arbre de contraintes
- Fichier: `cbs.py`

## 🔧 Fonctionnalités Implémentées

### Space-Time A*
- Extension d'A* à la dimension temporelle
- Gestion des contraintes vertex et edge
- Support des contraintes de goal

### Détection de Collisions
- Collisions vertex (même position, même temps)
- Collisions edge (échange de positions)
- Validation complète des solutions

### Contraintes
- **Vertex constraints**: Interdiction d'occuper une position
- **Edge constraints**: Interdiction de traverser une arête
- **Goal constraints**: Gestion des agents aux goals

## 🚀 Utilisation

### Installation
```bash
# Prérequis: Python 3.7+ avec numpy et matplotlib
pip install numpy matplotlib
```

### Exécution
```bash
# Test avec une instance spécifique
python run_experiments.py --instance instances/exp1.txt --solver CBS

# Test sur toutes les instances
python run_experiments.py --instance "instances/test_*" --solver CBS --batch

# Visualisation
python visualize.py --instance instances/exp1.txt --solver CBS
```

### Solveurs Disponibles
- `Independent`: Planification indépendante
- `Prioritized`: Planification prioritaire
- `CBS`: Conflict-Based Search

## 📊 Structure du Projet

```
PROJECT/
├── README.md                 # Documentation
├── run_experiments.py        # Script principal d'exécution
├── visualize.py             # Visualisation des solutions
├── independent.py           # Solveur indépendant
├── prioritized.py           # Solveur prioritaire
├── cbs.py                   # Conflict-Based Search
├── single_agent_planner.py  # Space-Time A*
├── instances/               # Instances de test
│   ├── exp*.txt            # Instances d'exemple
│   ├── test_*.txt          # Instances de test
│   └── min-sum-of-cost.csv # Résultats de référence
└── handout.pdf             # Énoncé du projet
```

## 🧪 Tests et Validation

Le projet a été validé sur 50 instances de test avec des résultats identiques aux solutions optimales de référence.

### Résultats de Performance
- **CBS**: Solutions optimales garanties, aucune collision
- **Prioritized**: Solutions rapides mais potentiellement sous-optimales
- **Independent**: Très rapide mais avec collisions

## 📈 Fonctionnalités Avancées

### Task 1: Space-Time A*
- ✅ Extension temporelle d'A*
- ✅ Contraintes vertex et edge
- ✅ Gestion des contraintes de goal
- ✅ Action d'attente

### Task 2: Prioritized Planning
- ✅ Contraintes vertex automatiques
- ✅ Contraintes edge et swapping
- ✅ Contraintes de goal persistantes
- ✅ Gestion des échecs avec horizon temporel

### Task 3: Conflict-Based Search
- ✅ Détection de collisions complète
- ✅ Standard splitting
- ✅ Recherche de haut niveau
- ✅ Validation sur toutes les instances

## 🎓 Contexte Académique

Projet réalisé dans le cadre du cours "Introduction to AI" - Semestre 6.

### Objectifs Pédagogiques
- Comprendre les algorithmes de planification multi-agents
- Implémenter des algorithmes d'IA complexes
- Analyser les compromis performance/optimalité
- Maîtriser les structures de données avancées

## 📝 Auteur

Mathias Goldmann - Semestre 6 AI

## 🔗 Références

- Conflict-Based Search for Optimal Multi-Agent Path Finding (Sharon et al.)
- Multi-Agent Path Finding: Definitions, Variants, and Benchmarks (Stern et al.) 