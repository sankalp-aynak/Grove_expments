import gzip
import pickle
import numpy as np
import os

bin_path = 'faces_encoded.pickle'

if os.path.isfile(bin_path):
    with gzip.open(bin_path, 'rb') as f:
        data = pickle.load(f)
        input_dataset, _ = data["x_data"], data["y_data"]

    print(f"Shape of input_dataset: {input_dataset.shape}")
    print(f"Data type (dtype) of input_dataset: {input_dataset.dtype}")

    # Check a few samples
    if input_dataset.shape[0] > 0:
        # Get the first sample
        first_sample = input_dataset[0]
        print(f"Shape of first sample: {first_sample.shape}")
        print(f"Data type (dtype) of first sample: {first_sample.dtype}")

        # Check min and max pixel values of the first sample
        print(f"Min pixel value in first sample: {np.min(first_sample)}")
        print(f"Max pixel value in first sample: {np.max(first_sample)}")

        # Check min and max pixel values across a small subset of the dataset
        subset_to_check = input_dataset[0:min(10, input_dataset.shape[0])] # Check first 10 or fewer samples
        print(f"Min pixel value in subset: {np.min(subset_to_check)}")
        print(f"Max pixel value in subset: {np.max(subset_to_check)}")

    else:
        print("Input dataset is empty.")
else:
    print(f"Error: {bin_path} not found.")