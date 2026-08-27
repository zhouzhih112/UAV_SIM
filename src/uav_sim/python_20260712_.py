# -*- coding: utf-8 -*-
"""LSTM Attack Detection - FIXED VERSION for Imbalanced Data"""

# ============================================================================
# STEP 1: INSTALL & IMPORT
# ============================================================================
!pip install pandas openpyxl numpy scikit-learn tensorflow matplotlib seaborn imbalanced-learn -q

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import seaborn as sns
from sklearn.preprocessing import StandardScaler
from sklearn.model_selection import train_test_split
from sklearn.metrics import confusion_matrix, classification_report
from imblearn.over_sampling import SMOTE
import tensorflow as tf
from tensorflow.keras.models import Sequential
from tensorflow.keras.layers import LSTM, Dense, Dropout, Bidirectional
from tensorflow.keras.callbacks import EarlyStopping, ReduceLROnPlateau
import warnings
warnings.filterwarnings('ignore')

print("="*60)
print("LSTM ATTACK DETECTION - FIXED VERSION")
print("="*60)

# ============================================================================
# STEP 2: LOAD DATA
# ============================================================================
from google.colab import files

print("\nUpload your dataset:")
uploaded = files.upload()

import os
file_name = [f for f in os.listdir() if f.endswith('.xlsx')][0]
print(f"\n✅ File loaded: {file_name}")

uav1 = pd.read_excel(file_name, sheet_name='UAV1')
uav2 = pd.read_excel(file_name, sheet_name='UAV2')
uav3 = pd.read_excel(file_name, sheet_name='UAV3')

# ============================================================================
# STEP 3: DATA PREPARATION - USE ALL UAVs
# ============================================================================
print("\n" + "="*60)
print("STEP 1: Data Preparation")
print("="*60)

feature_columns = ['x', 'y', 'h', 'V', 'chi', 'gamma', 
                   'mu', 'alpha', 'beta', 'p', 'q', 'r', 'T', 'psi2', 'psi3']

# Combine ALL UAVs for training (more diverse data)
all_data = pd.concat([uav1, uav2, uav3], ignore_index=True)
X = all_data[feature_columns].values
y = all_data['DoS_Flag'].values

print(f"Combined dataset: {X.shape[0]} samples")
print(f"DoS Attack: {np.sum(y)} ({np.sum(y)/len(y)*100:.1f}%)")
print(f"Normal: {np.sum(y==0)} ({np.sum(y==0)/len(y)*100:.1f}%)")

# ============================================================================
# STEP 4: SEQUENCE CREATION
# ============================================================================
print("\n" + "="*60)
print("STEP 2: Sequence Creation")
print("="*60)

def create_sequences(data, labels, seq_length=30):  # Reduced from 50 to 30
    X_seq, y_seq = [], []
    for i in range(len(data) - seq_length):
        X_seq.append(data[i:i+seq_length])
        y_seq.append(labels[i+seq_length])
    return np.array(X_seq), np.array(y_seq)

SEQ_LENGTH = 30
X_seq, y_seq = create_sequences(X, y, SEQ_LENGTH)
print(f"Sequences: {X_seq.shape}")

# ============================================================================
# STEP 5: NORMALIZE
# ============================================================================
scaler = StandardScaler()
X_flat = X_seq.reshape(-1, X_seq.shape[-1])
X_scaled_flat = scaler.fit_transform(X_flat)
X_scaled = X_scaled_flat.reshape(X_seq.shape)

# ============================================================================
# STEP 6: STRATIFIED SPLIT + SMOTE
# ============================================================================
print("\n" + "="*60)
print("STEP 3: Handling Class Imbalance with SMOTE")
print("="*60)

# Split first
X_train, X_temp, y_train, y_temp = train_test_split(
    X_scaled, y_seq, test_size=0.3, random_state=42, stratify=y_seq
)
X_val, X_test, y_val, y_test = train_test_split(
    X_temp, y_temp, test_size=0.5, random_state=42, stratify=y_temp
)

# Apply SMOTE to training data
print(f"Before SMOTE - Training Attack samples: {np.sum(y_train)}")
smote = SMOTE(random_state=42)
X_train_flat = X_train.reshape(X_train.shape[0], -1)
X_train_resampled, y_train_resampled = smote.fit_resample(X_train_flat, y_train)
X_train_resampled = X_train_resampled.reshape(-1, X_train.shape[1], X_train.shape[2])
print(f"After SMOTE - Training Attack samples: {np.sum(y_train_resampled)}")

# ============================================================================
# STEP 7: BUILD IMPROVED MODEL
# ============================================================================
print("\n" + "="*60)
print("STEP 4: Building Improved LSTM Model")
print("="*60)

def build_improved_model(input_shape):
    model = Sequential([
        # Bidirectional LSTM - captures patterns from both directions
        Bidirectional(LSTM(64, return_sequences=True), input_shape=input_shape),
        Dropout(0.3),
        
        Bidirectional(LSTM(32, return_sequences=False)),
        Dropout(0.3),
        
        Dense(16, activation='relu'),
        Dropout(0.2),
        
        Dense(8, activation='relu'),
        Dropout(0.2),
        
        Dense(1, activation='sigmoid')
    ])
    
    model.compile(
        optimizer=tf.keras.optimizers.Adam(learning_rate=0.001),
        loss='binary_crossentropy',
        metrics=['accuracy', tf.keras.metrics.Precision(), tf.keras.metrics.Recall()]
    )
    return model

model = build_improved_model((SEQ_LENGTH, X_train.shape[2]))
model.summary()

# ============================================================================
# STEP 8: TRAIN WITH BETTER CALLBACKS
# ============================================================================
print("\n" + "="*60)
print("STEP 5: Training Model")
print("="*60)

callbacks = [
    EarlyStopping(monitor='val_loss', patience=15, restore_best_weights=True, verbose=1),
    ReduceLROnPlateau(monitor='val_loss', factor=0.5, patience=5, min_lr=1e-6, verbose=1)
]

history = model.fit(
    X_train_resampled, y_train_resampled,
    epochs=100,
    batch_size=128,
    validation_data=(X_val, y_val),
    callbacks=callbacks,
    verbose=1
)

# ============================================================================
# STEP 9: EVALUATE
# ============================================================================
print("\n" + "="*60)
print("STEP 6: Evaluation")
print("="*60)

test_loss, test_acc, test_prec, test_rec = model.evaluate(X_test, y_test, verbose=0)
print(f"Test Accuracy: {test_acc:.4f}")
print(f"Test Precision: {test_prec:.4f}")
print(f"Test Recall: {test_rec:.4f}")

y_pred_prob = model.predict(X_test)
y_pred = (y_pred_prob > 0.5).astype(int).flatten()

# Confusion Matrix
cm = confusion_matrix(y_test, y_pred)
print("\nConfusion Matrix:")
print(cm)

# Classification Report
print("\nClassification Report:")
print(classification_report(y_test, y_pred, target_names=['Normal', 'Attack']))

# ============================================================================
# STEP 10: VISUALIZE
# ============================================================================
fig, axes = plt.subplots(1, 3, figsize=(15, 4))

# Loss
axes[0].plot(history.history['loss'], label='Train')
axes[0].plot(history.history['val_loss'], label='Val')
axes[0].set_xlabel('Epoch')
axes[0].set_ylabel('Loss')
axes[0].set_title('Loss')
axes[0].legend()
axes[0].grid(True)

# Accuracy
axes[1].plot(history.history['accuracy'], label='Train')
axes[1].plot(history.history['val_accuracy'], label='Val')
axes[1].set_xlabel('Epoch')
axes[1].set_ylabel('Accuracy')
axes[1].set_title('Accuracy')
axes[1].legend()
axes[1].grid(True)

# Confusion Matrix Heatmap
sns.heatmap(cm, annot=True, fmt='d', cmap='Blues', ax=axes[2],
            xticklabels=['Normal', 'Attack'],
            yticklabels=['Normal', 'Attack'])
axes[2].set_title('Confusion Matrix')

plt.tight_layout()
plt.show()

# ============================================================================
# STEP 11: TEST ON ALL UAVs
# ============================================================================
print("\n" + "="*60)
print("STEP 7: Cross-UAV Testing")
print("="*60)

def test_on_uav(uav_data, model, scaler, seq_length):
    X = uav_data[feature_columns].values
    y = uav_data['DoS_Flag'].values
    
    X_scaled = scaler.transform(X)
    X_seq, y_seq = create_sequences(X_scaled, y, seq_length)
    
    if len(X_seq) == 0:
        return None
    
    loss, acc, prec, rec = model.evaluate(X_seq, y_seq, verbose=0)
    return {'accuracy': acc, 'precision': prec, 'recall': rec}

print("\nResults on each UAV:")
for i, (uav, name) in enumerate(zip([uav1, uav2, uav3], ['UAV1', 'UAV2', 'UAV3']), 1):
    results = test_on_uav(uav, model, scaler, SEQ_LENGTH)
    if results:
        print(f"\n{name}:")
        print(f"  Accuracy: {results['accuracy']:.4f}")
        print(f"  Precision: {results['precision']:.4f}")
        print(f"  Recall: {results['recall']:.4f}")

# ============================================================================
# SUMMARY
# ============================================================================
print("\n" + "="*60)
print("SUMMARY")
print("="*60)
print(f"""
✅ Dataset: {file_name}
✅ Features: {len(feature_columns)}
✅ Sequence Length: {SEQ_LENGTH}
✅ SMOTE Applied: YES (balanced training data)
✅ Improved Model: Bidirectional LSTM + Dropout

📊 Results:
   - Test Accuracy: {test_acc:.4f}
   - Test Precision: {test_prec:.4f}
   - Test Recall: {test_rec:.4f}

🎯 Key Improvements:
1. Using ALL UAVs for training (more diverse data)
2. SMOTE to handle class imbalance
3. Bidirectional LSTM for better pattern capture
4. Reduced sequence length (30 instead of 50)
5. Better dropout rates (0.3 instead of 0.2)
6. Learning rate scheduling
""")