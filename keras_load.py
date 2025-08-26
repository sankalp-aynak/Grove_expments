import tensorflow as tf
import numpy as np
import os, gzip, pickle, sys

#################################################################################
input_dataset = None

#################################################################################
def load_data():
  global input_dataset
  bin_path = 'faces_encoded.pickle'
  if os.path.isfile(bin_path):
    with gzip.open(bin_path, 'rb') as f:
      data = pickle.load(f)
      input_dataset, _ = data["x_data"], data["y_data"]

#################################################################################
def representative_data_gen():
    global input_dataset
    for input_value in input_dataset[0:100]:  # Use ~100 samples
        input_value = np.expand_dims(input_value, axis=0)  # Add batch dimension
        input_value = input_value.astype(np.float32) / 255.0  # Normalize to [0, 1] range  
        yield [input_value]

################################################################################

print("Creating representative dataset")
load_data()

print("Loading model....")
model = tf.keras.models.load_model('blazeface.h5', compile=False)
print(model)

print("Creating model converter....")
converter = tf.lite.TFLiteConverter.from_keras_model(model)

converter.optimizations = [tf.lite.Optimize.DEFAULT]

converter.representative_dataset = representative_data_gen
converter.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS_INT8]

# Ensure input/output are also int8
converter.inference_input_type = tf.int8
converter.inference_output_type = tf.int8

# Convert and save
print("Converting Model....")
tflite_model = converter.convert()

with open("blaze_face_int8.tflite", "wb") as f:
    f.write(tflite_model)
print("Model converted and saved as blaze_face_int8.tflite")